#pragma once

#include <array>
#include <cstdint>
#include <string>

enum class TrackerRole : uint8_t {
  Unknown,
  Chest,
  LeftWrist,
  RightWrist,
  LeftFoot,
  RightFoot,
};

const char *TrackerRoleName(TrackerRole role);
TrackerRole ParseTrackerRole(const std::string &value);

struct DriverConfig {
  float wearer_height_m = 1.75f;
  uint32_t sensor_timeout_ms = 1500;
  float stationary_accel_threshold = 0.25f;
  uint32_t stationary_window_ms = 150;
  std::array<TrackerRole, 10> roles{};

  TrackerRole RoleFor(uint8_t id) const;
  bool LoadFromResource();
  bool IsValid() const;  // Production-grade validation of loaded config
};
