//============ Copyright (c) Valve Corporation, All rights reserved.
//============
#include "device_provider.h"

#include "driverlog.h"

vr::EVRInitError MyDeviceProvider::Init(vr::IVRDriverContext *pDriverContext) {

  VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);
  vr::VRDriverLog()->Log("asdfghjkl");

  client_connected_ = false;

  // Initialize array
  for (int i = 0; i < 10; ++i) {
    my_tracker_devices_[i] = nullptr;
  }

  // Initialize Winsock
  WSADATA wsa;
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    DriverLog("Failed to initialize Winsock. Error Code : %d", WSAGetLastError());
    return vr::VRInitError_Driver_Failed;
  }

  // Create UDP socket
  if ((udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)) == INVALID_SOCKET) {
    DriverLog("Could not create socket : %d", WSAGetLastError());
    return vr::VRInitError_Driver_Failed;
  }

  struct sockaddr_in server;
  server.sin_family = AF_INET;
  server.sin_addr.s_addr = INADDR_ANY; // Listen on all interfaces
  server.sin_port = htons(8080);

  // Bind
  if (bind(udpSocket, (struct sockaddr *)&server, sizeof(server)) == SOCKET_ERROR) {
    DriverLog("Bind failed with error code : %d", WSAGetLastError());
    return vr::VRInitError_Driver_Failed;
  }

  DriverLog("UDP Socket initialized on port 8080 for 5 IMUs");

  // Start the receiver thread
  isRunning = true;
  receiverThread = std::thread(&MyDeviceProvider::ReceiveLoop, this);

  return vr::VRInitError_None;
}

const char *const *MyDeviceProvider::GetInterfaceVersions() {
  return vr::k_InterfaceVersions;
}

bool MyDeviceProvider::ShouldBlockStandbyMode() { return false; }

void MyDeviceProvider::RunFrame() {

  // Check for any dynamically requested trackers
  {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      std::unique_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
      for (uint8_t id : pending_tracker_ids_) {
          if (!my_tracker_devices_[id]) {
              std::unique_ptr<MyTrackerDeviceDriver> tracker_device = std::make_unique<MyTrackerDeviceDriver>(id);
              
              if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
                      tracker_device->MyGetSerialNumber().c_str(),
                      vr::TrackedDeviceClass_GenericTracker, tracker_device.get())) {
                  DriverLog("Failed to create tracker device ID %d!", id);
              } else {
                  DriverLog("Successfully created dynamic tracker device ID %d", id);
                  my_tracker_devices_[id] = std::move(tracker_device);
              }
          }
      }
      pending_tracker_ids_.clear();
  }

  // Handle heartbeats
  if (client_connected_) {
      auto now = std::chrono::steady_clock::now();
      if (std::chrono::duration_cast<std::chrono::seconds>(now - last_heartbeat_time_).count() >= 2) {
          uint8_t hb = PACKET_HEARTBEAT;
          sendto(udpSocket, (const char*)&hb, sizeof(hb), 0,
                 (struct sockaddr*)&last_client_addr_, sizeof(last_client_addr_));
          last_heartbeat_time_ = now;
      }
  }

  {
      std::shared_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
      for (auto &tracker : my_tracker_devices_) {
        if (tracker) tracker->MyRunFrame();
      }

      vr::VREvent_t vrevent{};
      while (vr::VRServerDriverHost()->PollNextEvent(&vrevent,
                                                     sizeof(vr::VREvent_t))) {
        for (auto &tracker : my_tracker_devices_) {
          if (tracker) tracker->MyProcessEvent(vrevent);
        }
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

  if (receiverThread.joinable()) {
    receiverThread.join();
  }

  WSACleanup();

  for (auto &tracker : my_tracker_devices_) {
    tracker = nullptr;
  }
}

void MyDeviceProvider::ReceiveLoop() {
  char buffer[1024];
  struct sockaddr_in si_other;
  int slen = sizeof(si_other);

  DriverLog("Starting provider ReceiveLoop for dynamic handshake and ID packets...");

  while (isRunning) {
    // Waiting for data (blocking call)
    int recv_len = recvfrom(udpSocket, buffer, sizeof(buffer), 0,
                            (struct sockaddr *)&si_other, &slen);

    if (recv_len == SOCKET_ERROR) {
      if (isRunning) {
        DriverLog("recvfrom() failed with error code : %d", WSAGetLastError());
      }
      break;
    }

    if (recv_len >= 1) {
      uint8_t packet_type = static_cast<uint8_t>(buffer[0]);

      switch (packet_type) {
        case PACKET_HANDSHAKE_REQ: {
          if (recv_len >= sizeof(HandshakeReqPacket)) {
            HandshakeReqPacket* req = reinterpret_cast<HandshakeReqPacket*>(buffer);
            DriverLog("Received handshake request with %d active trackers.", req->active_tracker_count);

            // Capture client connection info for heartbeats
            last_client_addr_ = si_other;
            client_connected_ = true;
            last_heartbeat_time_ = std::chrono::steady_clock::now();

            // Queue the trackers for dynamic creation on main thread
            {
              std::lock_guard<std::mutex> lock(queue_mutex_);
              std::shared_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
              for (uint8_t i = 0; i < req->active_tracker_count; i++) {
                uint8_t id = req->active_tracker_ids[i];
                if (id < 10) {
                  bool already_pending = false;
                  for (uint8_t pending_id : pending_tracker_ids_) {
                    if (pending_id == id) already_pending = true;
                  }
                  if (!already_pending && my_tracker_devices_[id] == nullptr) {
                    pending_tracker_ids_.push_back(id);
                    DriverLog("Queuing tracker ID %d from handshake request", id);
                  }
                }
              }
            }

            // Send Handshake Acknowledgment back to client (ESP32)
            HandshakeAckPacket ack;
            ack.packet_type = PACKET_HANDSHAKE_ACK;
            ack.status = 0; // OK

            int send_result = sendto(udpSocket, (const char*)&ack, sizeof(HandshakeAckPacket), 0,
                                     (struct sockaddr*)&si_other, slen);
            if (send_result == SOCKET_ERROR) {
              DriverLog("Failed to send handshake ACK. Error: %d", WSAGetLastError());
            } else {
              DriverLog("Successfully sent handshake acknowledgment.");
            }
          }
          break;
        }

        case PACKET_IMU_DATA: {
          if (recv_len >= sizeof(IMUPacket)) {
            IMUPacket* imu_pkt = reinterpret_cast<IMUPacket*>(buffer);
            uint8_t id = imu_pkt->imu_id;
            if (id < 10) {
              std::shared_lock<std::shared_mutex> array_lock(tracker_array_mutex_);
              if (my_tracker_devices_[id] != nullptr) {
                // Update rotation for existing tracker
                my_tracker_devices_[id]->UpdateRotation(imu_pkt->w, imu_pkt->x, imu_pkt->z, -imu_pkt->y);
              } else {
                // Reset Command: Tracker not registered. Force ESP32 to restart Handshake.
                uint8_t reset_req = PACKET_HANDSHAKE_REQ;
                sendto(udpSocket, (const char*)&reset_req, sizeof(reset_req), 0,
                       (struct sockaddr*)&si_other, slen);
              }
            }
          }
          break;
        }

        default:
          // Unknown or unsupported packet type
          break;
      }
    }
  }

  DriverLog("Provider ReceiveLoop finished.");
}
