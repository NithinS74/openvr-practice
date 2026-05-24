//============ Copyright (c) Valve Corporation, All rights reserved.
//============
#include "tracker_device_driver.h"
#include "common.h"
#include "driverlog.h"
#include "vrmath.h"

#include <cstdio>

#pragma comment(lib, "ws2_32.lib")

// Settings definitions
static const char *my_tracker_main_settings_section = "driver_simpletrackers";
static const char *my_tracker_settings_key_model_number =
    "mytracker_model_number";

MyTrackerDeviceDriver::MyTrackerDeviceDriver(unsigned int my_tracker_id) {
  my_tracker_id_ = my_tracker_id;

  is_active_ = false;

  // Initialize a neutral rotation identity
  currentRotation.w = 1.0f;
  currentRotation.x = 0.0f;
  currentRotation.y = 0.0f;
  currentRotation.z = 0.0f;

  // Retrieve model number from settings
  char model_number[1024];
  vr::VRSettings()->GetString(my_tracker_main_settings_section,
                              my_tracker_settings_key_model_number,
                              model_number, sizeof(model_number));
  my_device_model_number_ = model_number;

  // Generate a unique serial number
  my_device_serial_number_ =
      my_device_model_number_ + std::to_string(my_tracker_id);

  DriverLog("My Controller Model Number: %s", my_device_model_number_.c_str());
  DriverLog("My Controller Serial Number: %s",
            my_device_serial_number_.c_str());
}

vr::EVRInitError MyTrackerDeviceDriver::Activate(uint32_t unObjectId) {
  is_active_ = true;
  my_device_index_ = unObjectId;

  // Get the property container
  vr::PropertyContainerHandle_t container =
      vr::VRProperties()->TrackedDeviceToPropertyContainer(my_device_index_);

  // Set standard properties
  vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String,
                                        my_device_model_number_.c_str());
  vr::VRProperties()->SetStringProperty(
      container, vr::Prop_InputProfilePath_String,
      "{simpletrackers}/input/mytracker_profile.json");

  // Set up input components (buttons/triggers)
  vr::VRDriverInput()->CreateBooleanComponent(
      container, "/input/grip/click", &input_handles_[MyComponent_grip_click]);
  vr::VRDriverInput()->CreateScalarComponent(
      container, "/input/trigger/value",
      &input_handles_[MyComponent_trigger_value], vr::VRScalarType_Absolute,
      vr::VRScalarUnits_NormalizedOneSided);
  vr::VRDriverInput()->CreateBooleanComponent(
      container, "/input/trigger/click",
      &input_handles_[MyComponent_trigger_click]);

  // -------------------------------------------------------------------------

  // -------------------------------------------------------------------------

  return vr::VRInitError_None;
}

void MyTrackerDeviceDriver::UpdateRotation(float w, float x, float y, float z) {
  if (!is_active_) return;

  {
    std::lock_guard<std::mutex> lock(dataMutex);
    currentRotation.w = w;
    currentRotation.x = x;
    currentRotation.y = y;
    currentRotation.z = z;
  }

  // Notify SteamVR that we have a new pose
  if (my_device_index_ != vr::k_unTrackedDeviceIndexInvalid) {
    vr::VRServerDriverHost()->TrackedDevicePoseUpdated(
        my_device_index_, GetPose(), sizeof(vr::DriverPose_t));
  }
}

vr::DriverPose_t MyTrackerDeviceDriver::GetPose() {
  vr::DriverPose_t pose = {0};

  // Always valid
  pose.poseIsValid = true;
  pose.deviceIsConnected = true;
  pose.result = vr::TrackingResult_Running_OK;

  // Set World<->Driver transform to identity
  pose.qWorldFromDriverRotation.w = 1.f;
  pose.qDriverFromHeadRotation.w = 1.f;

  // Since we only have an IMU, we cannot track position changes (drift is too
  // high).
  pose.vecPosition[0] = 0.0f;
  pose.vecPosition[1] = 1.0f; // 1 meter up (approx waist height)
  pose.vecPosition[2] = 0.0f;

  // Rotation: Read from our thread-safe variable
  {
    std::lock_guard<std::mutex> lock(dataMutex);
    pose.qRotation = currentRotation;
  }

  return pose;
}

void MyTrackerDeviceDriver::Deactivate() {

  is_active_ = false;
  my_device_index_ = vr::k_unTrackedDeviceIndexInvalid;
}

void *
MyTrackerDeviceDriver::GetComponent(const char *pchComponentNameAndVersion) {
  return nullptr;
}

void MyTrackerDeviceDriver::DebugRequest(const char *pchRequest,
                                         char *pchResponseBuffer,
                                         uint32_t unResponseBufferSize) {
  if (unResponseBufferSize >= 1)
    pchResponseBuffer[0] = 0;
}

void MyTrackerDeviceDriver::EnterStandby() {
  DriverLog("Tracker has been put into standby");
}

void MyTrackerDeviceDriver::MyRunFrame() {
  vr::VRDriverLog()->Log("hear beat!");
}

void MyTrackerDeviceDriver::MyProcessEvent(const vr::VREvent_t &vrevent) {}

const std::string &MyTrackerDeviceDriver::MyGetSerialNumber() {
  return my_device_serial_number_;
}
