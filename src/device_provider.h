//============ Copyright (c) Valve Corporation, All rights reserved. ============
#pragma once

#include <memory>
#include <vector>
#include <array>
#include <thread>
#include <atomic>
#include <mutex>
#include <shared_mutex>
#include <chrono>
#include <winsock2.h>
#include <ws2tcpip.h>

#include "openvr_driver.h"
#include "driver_config.h"
#include "tracker_device_driver.h"
#include "common.h"
#include "tracking_solver.h"

// make sure your class is publicly inheriting vr::IServerTrackedDeviceProvider!
class MyDeviceProvider : public vr::IServerTrackedDeviceProvider
{
public:
	vr::EVRInitError Init( vr::IVRDriverContext *pDriverContext ) override;
	const char *const *GetInterfaceVersions() override;

	void RunFrame() override;

	bool ShouldBlockStandbyMode() override;
	void EnterStandby() override;
	void LeaveStandby() override;

	void Cleanup() override;

private:
	std::array<std::unique_ptr<MyTrackerDeviceDriver>, 10> my_tracker_devices_;
	std::shared_mutex tracker_array_mutex_;

	std::vector<uint8_t> pending_tracker_ids_;
	std::mutex queue_mutex_;

	// --- Networking & Threading Members ---
	SOCKET udpSocket = INVALID_SOCKET;
	std::thread receiverThread;
	std::atomic<bool> isRunning{false};
	DriverConfig config_;
	std::unique_ptr<TrackingSolver> solver_;
	std::array<std::chrono::steady_clock::time_point, 10> last_packet_time_{};
	std::mutex packet_time_mutex_;
	bool calibration_key_down_ = false;

	// For heartbeats
	struct sockaddr_in last_client_addr_;
	std::atomic<bool> client_connected_;
	std::mutex client_mutex_;
	std::chrono::steady_clock::time_point last_heartbeat_time_;

	void ReceiveLoop();
};
