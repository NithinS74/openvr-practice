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
#include "tracker_device_driver.h"
#include "common.h"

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
	SOCKET udpSocket;
	std::thread receiverThread;
	std::atomic<bool> isRunning;

	// For heartbeats
	struct sockaddr_in last_client_addr_;
	std::atomic<bool> client_connected_;
	std::chrono::steady_clock::time_point last_heartbeat_time_;

	void ReceiveLoop();
};