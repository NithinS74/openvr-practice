#pragma once

#include "driver_config.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>

#include "openvr_driver.h"

struct SolverPose {
  vr::HmdQuaternion_t rotation{1.0, 0.0, 0.0, 0.0};
  vr::HmdVector3_t position{{0.0, 0.0, 0.0}};
  bool valid = false;
  bool calibrated = false;
};

class TrackingSolver {
public:
  explicit TrackingSolver(const DriverConfig &config);

  void UpdateSample(uint8_t id, float w, float x, float y, float z, float ax,
                    float ay, float az,
                    std::chrono::steady_clock::time_point received_at);
  void BeginCalibration(std::chrono::steady_clock::time_point now);
  void RunFrame(std::chrono::steady_clock::time_point now);
  SolverPose GetPose(uint8_t id) const;
  bool IsCalibrated() const;

private:
  struct SensorState {
    vr::HmdQuaternion_t raw_rotation{1.0, 0.0, 0.0, 0.0};
    vr::HmdQuaternion_t reference_rotation{1.0, 0.0, 0.0, 0.0};
    vr::HmdQuaternion_t corrected_rotation{1.0, 0.0, 0.0, 0.0};
    vr::HmdVector3_t position{{0.0, 0.0, 0.0}};
    vr::HmdVector3_t initial_position{{0.0, 0.0, 0.0}};
    vr::HmdVector3_t velocity{{0.0, 0.0, 0.0}};
    vr::HmdVector3_t calibration_sum{{0.0, 0.0, 0.0}};
    double calibration_w = 0.0;
    uint32_t calibration_samples = 0;
    std::chrono::steady_clock::time_point last_sample{};
    std::chrono::steady_clock::time_point stationary_since{};
    bool has_sample = false;
  };

  void FinishCalibrationLocked(std::chrono::steady_clock::time_point now);
  void ApplyBodyConstraintsLocked();
  void ResetInitialPositionsLocked();

  DriverConfig config_;
  std::array<SensorState, 10> sensors_{};
  mutable std::mutex mutex_;
  bool calibration_active_ = false;
  bool calibrated_ = false;
  std::chrono::steady_clock::time_point calibration_started_{};
};
