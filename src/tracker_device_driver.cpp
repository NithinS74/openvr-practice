//============ Copyright (c) Valve Corporation, All rights reserved.
//============
#include "tracker_device_driver.h"

#include "driverlog.h"

static const char *my_tracker_main_settings_section = "driver_simpletrackers";
static const char *my_tracker_settings_key_model_number =
    "mytracker_model_number";

MyTrackerDeviceDriver::MyTrackerDeviceDriver(unsigned int my_tracker_id)
    : my_tracker_id_(my_tracker_id),
      my_device_index_(vr::k_unTrackedDeviceIndexInvalid),
      is_active_(false) {
  char model_number[1024] = {};
  vr::VRSettings()->GetString(my_tracker_main_settings_section,
                              my_tracker_settings_key_model_number,
                              model_number, sizeof(model_number));
  my_device_model_number_ = model_number[0] ? model_number : "WiredIMUTracker";
  my_device_serial_number_ = "wired-imu-channel-" +
                             std::to_string(my_tracker_id_);
  DriverLog("Tracker %u serial: %s", my_tracker_id_,
            my_device_serial_number_.c_str());
}

vr::EVRInitError MyTrackerDeviceDriver::Activate(uint32_t unObjectId) {
  my_device_index_.store(unObjectId);
  is_active_.store(true);

  const vr::PropertyContainerHandle_t container =
      vr::VRProperties()->TrackedDeviceToPropertyContainer(
          my_device_index_.load());
  vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String,
                                        my_device_model_number_.c_str());
  vr::VRProperties()->SetStringProperty(container,
                                        vr::Prop_SerialNumber_String,
                                        my_device_serial_number_.c_str());
  vr::VRProperties()->SetStringProperty(container,
                                        vr::Prop_ManufacturerName_String,
                                        "Wired IMU Tracker");
  vr::VRProperties()->SetStringProperty(container,
                                        vr::Prop_TrackingSystemName_String,
                                        "wiredimu");
  vr::VRProperties()->SetStringProperty(container,
                                        vr::Prop_ControllerType_String,
                                        "vive_tracker");
  vr::VRProperties()->SetStringProperty(container,
                                        vr::Prop_RegisteredDeviceType_String,
                                        "vive_tracker");
  vr::VRProperties()->SetStringProperty(
      container, vr::Prop_InputProfilePath_String,
      "{simpletrackers}/input/mytracker_profile.json");

  vr::VRDriverInput()->CreateBooleanComponent(
      container, "/input/grip/click", &input_handles_[MyComponent_grip_click]);
  vr::VRDriverInput()->CreateScalarComponent(
      container, "/input/trigger/value",
      &input_handles_[MyComponent_trigger_value], vr::VRScalarType_Absolute,
      vr::VRScalarUnits_NormalizedOneSided);
  vr::VRDriverInput()->CreateBooleanComponent(
      container, "/input/trigger/click",
      &input_handles_[MyComponent_trigger_click]);

  return vr::VRInitError_None;
}

void MyTrackerDeviceDriver::UpdatePose(const SolverPose &pose, bool connected) {
  {
    std::lock_guard<std::mutex> lock(dataMutex);
    current_rotation_ = pose.rotation;
    current_position_ = pose.position;
    pose_is_valid_ = pose.valid;
  }
  is_connected_.store(connected);

  const vr::TrackedDeviceIndex_t index = my_device_index_.load();
  if (is_active_.load() && index != vr::k_unTrackedDeviceIndexInvalid) {
    vr::VRServerDriverHost()->TrackedDevicePoseUpdated(index, GetPose(),
                                                       sizeof(vr::DriverPose_t));
  }
}

void MyTrackerDeviceDriver::SetConnected(bool connected) {
  const bool was_connected = is_connected_.exchange(connected);
  if (was_connected == connected) return;

  DriverLog("Tracker %u is %s", my_tracker_id_,
            connected ? "connected" : "stale/disconnected");
  const vr::TrackedDeviceIndex_t index = my_device_index_.load();
  if (is_active_.load() && index != vr::k_unTrackedDeviceIndexInvalid) {
    vr::VRServerDriverHost()->TrackedDevicePoseUpdated(index, GetPose(),
                                                       sizeof(vr::DriverPose_t));
  }
}

vr::DriverPose_t MyTrackerDeviceDriver::GetPose() {
  vr::DriverPose_t pose = {};
  pose.qWorldFromDriverRotation.w = 1.0;
  pose.qDriverFromHeadRotation.w = 1.0;

  {
    std::lock_guard<std::mutex> lock(dataMutex);
    pose.qRotation = current_rotation_;
    pose.vecPosition[0] = current_position_.v[0];
    pose.vecPosition[1] = current_position_.v[1];
    pose.vecPosition[2] = current_position_.v[2];
    pose.poseIsValid = pose_is_valid_ && is_connected_.load();
  }
  pose.deviceIsConnected = is_connected_.load();
  pose.result = pose.poseIsValid ? vr::TrackingResult_Running_OK
                                 : vr::TrackingResult_Uninitialized;
  return pose;
}

void MyTrackerDeviceDriver::Deactivate() {
  is_active_.store(false);
  is_connected_.store(false);
  my_device_index_.store(vr::k_unTrackedDeviceIndexInvalid);
}

void *MyTrackerDeviceDriver::GetComponent(
    const char *pchComponentNameAndVersion) {
  return nullptr;
}

void MyTrackerDeviceDriver::DebugRequest(const char *pchRequest,
                                         char *pchResponseBuffer,
                                         uint32_t unResponseBufferSize) {
  if (unResponseBufferSize >= 1) pchResponseBuffer[0] = 0;
}

void MyTrackerDeviceDriver::EnterStandby() {
  DriverLog("Tracker %u has entered standby", my_tracker_id_);
}

void MyTrackerDeviceDriver::MyRunFrame() {}

void MyTrackerDeviceDriver::MyProcessEvent(const vr::VREvent_t &vrevent) {}

const std::string &MyTrackerDeviceDriver::MyGetSerialNumber() {
  return my_device_serial_number_;
}
