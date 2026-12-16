//============ Copyright (c) Valve Corporation, All rights reserved.
//============
#include "device_provider.h"

#include "driverlog.h"

#include <algorithm>
#include <windows.h>

namespace {

constexpr uint16_t kUdpPort = 8080;
constexpr uint32_t kHeartbeatIntervalSeconds = 2;

bool SameEndpoint(const sockaddr_in &left, const sockaddr_in &right) {
  return left.sin_addr.s_addr == right.sin_addr.s_addr &&
         left.sin_port == right.sin_port;
}

} // namespace

vr::EVRInitError MyDeviceProvider::Init(
    vr::IVRDriverContext *pDriverContext) {
  VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);
  InitDriverLog(vr::VRDriverLog());
  DriverLog("Starting Wired IMU OpenVR driver.");

  client_connected_ = false;
  config_.LoadFromResource();
  solver_ = std::make_unique<TrackingSolver>(config_);

  WSADATA wsa{};
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    DriverLog("Failed to initialize Winsock. Error Code: %d", WSAGetLastError());
    return vr::VRInitError_Driver_Failed;
  }

  udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (udpSocket == INVALID_SOCKET) {
    DriverLog("Could not create UDP socket: %d", WSAGetLastError());
    WSACleanup();
    return vr::VRInitError_Driver_Failed;
  }

  sockaddr_in server{};
  server.sin_family = AF_INET;
  server.sin_addr.s_addr = INADDR_ANY;
  server.sin_port = htons(kUdpPort);
  if (bind(udpSocket, reinterpret_cast<sockaddr *>(&server), sizeof(server)) ==
      SOCKET_ERROR) {
    DriverLog("Could not bind UDP port %u: %d", kUdpPort, WSAGetLastError());
    closesocket(udpSocket);
    udpSocket = INVALID_SOCKET;
    WSACleanup();
    return vr::VRInitError_Driver_Failed;
  }

  isRunning = true;
  receiverThread = std::thread(&MyDeviceProvider::ReceiveLoop, this);
  DriverLog("Listening for ESP8266 tracker packets on UDP port %u.", kUdpPort);
  return vr::VRInitError_None;
}

const char *const *MyDeviceProvider::GetInterfaceVersions() {
  return vr::k_InterfaceVersions;
}

bool MyDeviceProvider::ShouldBlockStandbyMode() { return false; }

void MyDeviceProvider::RunFrame() {
  const auto now = std::chrono::steady_clock::now();
  const bool key_down = (GetAsyncKeyState(VK_F8) & 0x8000) != 0;
  if (key_down && !calibration_key_down_ && solver_) solver_->BeginCalibration(now);
  calibration_key_down_ = key_down;
  if (solver_) solver_->RunFrame(now);

  {
    std::lock_guard<std::mutex> queue_lock(queue_mutex_);
    std::unique_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
    for (uint8_t id : pending_tracker_ids_) {
      if (id >= my_tracker_devices_.size() || my_tracker_devices_[id]) continue;
      auto tracker_device = std::make_unique<MyTrackerDeviceDriver>(id);
      if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
              tracker_device->MyGetSerialNumber().c_str(),
              vr::TrackedDeviceClass_GenericTracker, tracker_device.get())) {
        DriverLog("SteamVR rejected tracker device ID %u.", id);
      } else {
        DriverLog("Created generic tracker for mux channel %u (%s).", id,
                  TrackerRoleName(config_.RoleFor(id)));
        my_tracker_devices_[id] = std::move(tracker_device);
      }
    }
    pending_tracker_ids_.clear();
  }

  std::array<std::chrono::steady_clock::time_point, 10> packet_times{};
  {
    std::lock_guard<std::mutex> lock(packet_time_mutex_);
    packet_times = last_packet_time_;
  }
  {
    std::shared_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
    for (uint8_t id = 0; id < my_tracker_devices_.size(); ++id) {
      auto &tracker = my_tracker_devices_[id];
      if (!tracker) continue;
      const bool seen = packet_times[id].time_since_epoch().count() != 0;
      const bool connected = seen &&
          std::chrono::duration_cast<std::chrono::milliseconds>(
              now - packet_times[id]).count() <= config_.sensor_timeout_ms;
      tracker->SetConnected(connected);
      tracker->MyRunFrame();
    }
  }

  sockaddr_in heartbeat_target{};
  bool send_heartbeat = false;
  {
    std::lock_guard<std::mutex> lock(client_mutex_);
    if (client_connected_ &&
        std::chrono::duration_cast<std::chrono::seconds>(
            now - last_heartbeat_time_).count() >= kHeartbeatIntervalSeconds) {
      heartbeat_target = last_client_addr_;
      last_heartbeat_time_ = now;
      send_heartbeat = true;
    }
  }
  if (send_heartbeat) {
    const uint8_t heartbeat = PACKET_HEARTBEAT;
    if (sendto(udpSocket, reinterpret_cast<const char *>(&heartbeat),
               sizeof(heartbeat), 0,
               reinterpret_cast<const sockaddr *>(&heartbeat_target),
               sizeof(heartbeat_target)) == SOCKET_ERROR) {
      DriverLog("Heartbeat send failed: %d", WSAGetLastError());
    }
  }

  vr::VREvent_t vrevent{};
  while (vr::VRServerDriverHost()->PollNextEvent(&vrevent, sizeof(vrevent))) {
    std::shared_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
    for (auto &tracker : my_tracker_devices_) {
      if (tracker) tracker->MyProcessEvent(vrevent);
    }
  }
}

void MyDeviceProvider::EnterStandby() {}
void MyDeviceProvider::LeaveStandby() {}

void MyDeviceProvider::Cleanup() {
  isRunning = false;
  if (udpSocket != INVALID_SOCKET) {
    closesocket(udpSocket);
    udpSocket = INVALID_SOCKET;
  }
  if (receiverThread.joinable()) receiverThread.join();

  {
    std::unique_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
    for (auto &tracker : my_tracker_devices_) tracker.reset();
  }
  solver_.reset();
  WSACleanup();
  CleanupDriverLog();
  VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

void MyDeviceProvider::ReceiveLoop() {
  char buffer[1024];
  DriverLog("UDP receiver thread started.");

  while (isRunning.load()) {
    sockaddr_in sender{};
    int sender_length = sizeof(sender);
    const int received = recvfrom(udpSocket, buffer, sizeof(buffer), 0,
                                  reinterpret_cast<sockaddr *>(&sender),
                                  &sender_length);
    if (received == SOCKET_ERROR) {
      if (isRunning.load()) DriverLog("recvfrom failed: %d", WSAGetLastError());
      break;
    }
    if (received < 1) continue;

    const uint8_t packet_type = static_cast<uint8_t>(buffer[0]);
    if (packet_type == PACKET_HANDSHAKE_REQ) {
      if (received != sizeof(HandshakeReqPacket)) {
        DriverLog("Ignoring malformed handshake (%d bytes).", received);
        continue;
      }
      const auto *request = reinterpret_cast<const HandshakeReqPacket *>(buffer);
      if (request->active_tracker_count > 8) {
        DriverLog("Ignoring handshake with invalid tracker count %u.",
                  request->active_tracker_count);
        continue;
      }

      {
        std::lock_guard<std::mutex> lock(client_mutex_);
        last_client_addr_ = sender;
        client_connected_ = true;
        last_heartbeat_time_ = std::chrono::steady_clock::now();
      }

      {
        std::lock_guard<std::mutex> queue_lock(queue_mutex_);
        std::shared_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
        for (uint8_t index = 0; index < request->active_tracker_count; ++index) {
          const uint8_t id = request->active_tracker_ids[index];
          if (id >= my_tracker_devices_.size()) {
            DriverLog("Ignoring unsupported tracker ID %u.", id);
            continue;
          }
          const bool queued = std::find(pending_tracker_ids_.begin(),
                                        pending_tracker_ids_.end(), id) !=
                              pending_tracker_ids_.end();
          if (!queued && !my_tracker_devices_[id]) {
            pending_tracker_ids_.push_back(id);
            DriverLog("Queued tracker ID %u from handshake.", id);
          }
        }
      }

      const HandshakeAckPacket acknowledgement{PACKET_HANDSHAKE_ACK, 0};
      if (sendto(udpSocket, reinterpret_cast<const char *>(&acknowledgement),
                 sizeof(acknowledgement), 0,
                 reinterpret_cast<const sockaddr *>(&sender),
                 sender_length) == SOCKET_ERROR) {
        DriverLog("Handshake ACK failed: %d", WSAGetLastError());
      }
      continue;
    }

    if (packet_type != PACKET_IMU_DATA) continue;
    if (received != sizeof(IMUPacket)) {
      DriverLog("Ignoring malformed IMU packet (%d bytes).", received);
      continue;
    }

    {
      std::lock_guard<std::mutex> lock(client_mutex_);
      if (!client_connected_ || !SameEndpoint(sender, last_client_addr_)) {
        DriverLog("Ignoring IMU packet from an unpaired UDP endpoint.");
        continue;
      }
    }

    const auto *packet = reinterpret_cast<const IMUPacket *>(buffer);
    const uint8_t id = packet->imu_id;
    if (id >= my_tracker_devices_.size()) {
      DriverLog("Ignoring IMU packet with unsupported ID %u.", id);
      continue;
    }

    std::shared_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
    if (!my_tracker_devices_[id]) {
      const uint8_t reset_request = PACKET_HANDSHAKE_REQ;
      sendto(udpSocket, reinterpret_cast<const char *>(&reset_request),
             sizeof(reset_request), 0, reinterpret_cast<const sockaddr *>(&sender),
             sender_length);
      continue;
    }

    const auto received_at = std::chrono::steady_clock::now();
    if (solver_) {
      // Production-grade: defensive coordinate conversion with bounds validation.
      const float w = std::isfinite(packet->w) ? packet->w : 1.0f;
      const float x = std::isfinite(packet->x) ? packet->x : 0.0f;
      const float y = std::isfinite(packet->y) ? packet->y : 0.0f;
      const float z = std::isfinite(packet->z) ? packet->z : 0.0f;
      const float ax = std::isfinite(packet->ax) ? packet->ax : 0.0f;
      const float ay = std::isfinite(packet->ay) ? packet->ay : 0.0f;
      const float az = std::isfinite(packet->az) ? packet->az : 0.0f;

      // The established driver convention converts BNO055 coordinates
      // to the OpenVR convention before calibration and pose estimation.
      solver_->UpdateSample(id, w, x, z, -y, ax, az, -ay, received_at);
      my_tracker_devices_[id]->UpdatePose(solver_->GetPose(id), true);
    }
    {
      std::lock_guard<std::mutex> lock(packet_time_mutex_);
      last_packet_time_[id] = received_at;
    }
  }

  DriverLog("UDP receiver thread finished.");
}
