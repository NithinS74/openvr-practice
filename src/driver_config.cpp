#include "driver_config.h"

#include "driverlog.h"

#include <fstream>
#include <regex>
#include <sstream>

#include "openvr_driver.h"

const char *TrackerRoleName(TrackerRole role) {
  switch (role) {
  case TrackerRole::Chest:
    return "chest";
  case TrackerRole::LeftWrist:
    return "left_wrist";
  case TrackerRole::RightWrist:
    return "right_wrist";
  case TrackerRole::LeftFoot:
    return "left_foot";
  case TrackerRole::RightFoot:
    return "right_foot";
  default:
    return "unknown";
  }
}

TrackerRole ParseTrackerRole(const std::string &value) {
  if (value == "chest") return TrackerRole::Chest;
  if (value == "left_wrist") return TrackerRole::LeftWrist;
  if (value == "right_wrist") return TrackerRole::RightWrist;
  if (value == "left_foot") return TrackerRole::LeftFoot;
  if (value == "right_foot") return TrackerRole::RightFoot;
  return TrackerRole::Unknown;
}

TrackerRole DriverConfig::RoleFor(uint8_t id) const {
  return id < roles.size() ? roles[id] : TrackerRole::Unknown;
}

namespace {

bool ParsePositiveFloat(const std::string &contents, const char *key, float *out) {
  const std::regex pattern(std::string("\\\"") + key +
                           "\\\"\\s*:\\s*([0-9]+(?:\\.[0-9]+)?)");
  std::smatch match;
  if (!std::regex_search(contents, match, pattern)) return false;
  try {
    const float value = std::stof(match[1].str());
    if (value <= 0.0f) return false;
    *out = value;
    return true;
  } catch (...) {
    return false;
  }
}

bool ParsePositiveInteger(const std::string &contents, const char *key,
                          uint32_t *out) {
  const std::regex pattern(std::string("\\\"") + key +
                           "\\\"\\s*:\\s*([0-9]+)");
  std::smatch match;
  if (!std::regex_search(contents, match, pattern)) return false;
  try {
    const unsigned long value = std::stoul(match[1].str());
    if (value == 0 || value > UINT32_MAX) return false;
    *out = static_cast<uint32_t>(value);
    return true;
  } catch (...) {
    return false;
  }
}

} // namespace

bool DriverConfig::LoadFromResource() {
  char path[1024] = {};
  const uint32_t required = vr::VRResources()->GetResourceFullPath(
      "{simpletrackers}/tracker_config.json", "", path, sizeof(path));
  if (required == 0 || required >= sizeof(path)) {
    DriverLog("tracker_config.json was not found; all trackers will remain generic to the solver.");
    return false;
  }

  std::ifstream file(path, std::ios::in | std::ios::binary);
  if (!file) {
    DriverLog("Could not open tracker configuration at %s", path);
    return false;
  }

  std::ostringstream stream;
  stream << file.rdbuf();
  const std::string contents = stream.str();

  float height = wearer_height_m;
  float threshold = stationary_accel_threshold;
  uint32_t timeout = sensor_timeout_ms;
  uint32_t stationary_window = stationary_window_ms;
  ParsePositiveFloat(contents, "wearer_height_m", &height);
  ParsePositiveFloat(contents, "stationary_accel_threshold", &threshold);
  ParsePositiveInteger(contents, "sensor_timeout_ms", &timeout);
  ParsePositiveInteger(contents, "stationary_window_ms", &stationary_window);

  if (height < 1.0f || height > 2.5f || threshold > 5.0f ||
      timeout < 100 || timeout > 10000 || stationary_window > 5000) {
    DriverLog("tracker_config.json contains values outside safe limits.");
    return false;
  }

  std::array<TrackerRole, 10> parsed_roles{};
  const std::regex role_pattern("\\\"([0-9]+)\\\"\\s*:\\s*\\\"([a-z_]+)\\\"");
  for (std::sregex_iterator it(contents.begin(), contents.end(), role_pattern),
       end; it != end; ++it) {
    unsigned long id = 0;
    try {
      id = std::stoul((*it)[1].str());
    } catch (...) {
      DriverLog("Ignoring invalid tracker ID in tracker_config.json.");
      continue;
    }
    const TrackerRole role = ParseTrackerRole((*it)[2].str());
    if (id >= parsed_roles.size() || role == TrackerRole::Unknown) {
      DriverLog("Ignoring invalid tracker role mapping %s -> %s",
                (*it)[1].str().c_str(), (*it)[2].str().c_str());
      continue;
    }
    for (size_t index = 0; index < parsed_roles.size(); ++index) {
      if (parsed_roles[index] == role && index != id) {
        DriverLog("Duplicate solver role %s in tracker_config.json",
                  TrackerRoleName(role));
        return false;
      }
    }
    parsed_roles[id] = role;
  }

  wearer_height_m = height;
  stationary_accel_threshold = threshold;
  sensor_timeout_ms = timeout;
  stationary_window_ms = stationary_window;
  roles = parsed_roles;
  DriverLog("Loaded tracker configuration from %s (height %.2fm)", path,
            wearer_height_m);
  return true;
}

bool DriverConfig::IsValid() const {
  if (wearer_height_m < 1.0f || wearer_height_m > 2.5f) return false;
  if (stationary_accel_threshold <= 0.0f || stationary_accel_threshold > 5.0f) return false;
  if (sensor_timeout_ms < 100 || sensor_timeout_ms > 10000) return false;
  if (stationary_window_ms == 0 || stationary_window_ms > 5000) return false;
  return true;
}
