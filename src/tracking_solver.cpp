#include "tracking_solver.h"

#include "driverlog.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double kCalibrationSeconds = 2.0;
constexpr double kMaxIntegrationSeconds = 0.05;

double Dot(const vr::HmdQuaternion_t &a, const vr::HmdQuaternion_t &b) {
  return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

vr::HmdQuaternion_t Normalize(vr::HmdQuaternion_t q) {
  const double length = std::sqrt(Dot(q, q));
  if (length < 0.00001 || !std::isfinite(length)) return {1.0, 0.0, 0.0, 0.0};
  q.w /= length;
  q.x /= length;
  q.y /= length;
  q.z /= length;
  return q;
}

vr::HmdQuaternion_t Inverse(const vr::HmdQuaternion_t &q) {
  return {q.w, -q.x, -q.y, -q.z};
}

vr::HmdQuaternion_t Multiply(const vr::HmdQuaternion_t &a,
                              const vr::HmdQuaternion_t &b) {
  return Normalize({a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w});
}

vr::HmdVector3_t Rotate(const vr::HmdQuaternion_t &q,
                         const vr::HmdVector3_t &v) {
  const float qw = static_cast<float>(q.w);
  const vr::HmdVector3_t qv{{static_cast<float>(q.x), static_cast<float>(q.y),
                             static_cast<float>(q.z)}};
  const vr::HmdVector3_t cross{{
      qv.v[1] * v.v[2] - qv.v[2] * v.v[1],
      qv.v[2] * v.v[0] - qv.v[0] * v.v[2],
      qv.v[0] * v.v[1] - qv.v[1] * v.v[0],
  }};
  const vr::HmdVector3_t twice_cross{{2.0f * cross.v[0], 2.0f * cross.v[1],
                                       2.0f * cross.v[2]}};
  const vr::HmdVector3_t q_cross{{
      qv.v[1] * twice_cross.v[2] - qv.v[2] * twice_cross.v[1],
      qv.v[2] * twice_cross.v[0] - qv.v[0] * twice_cross.v[2],
      qv.v[0] * twice_cross.v[1] - qv.v[1] * twice_cross.v[0],
  }};
  return {{v.v[0] + qw * twice_cross.v[0] + q_cross.v[0],
           v.v[1] + qw * twice_cross.v[1] + q_cross.v[1],
           v.v[2] + qw * twice_cross.v[2] + q_cross.v[2]}};
}

double Length(const vr::HmdVector3_t &v) {
  return std::sqrt(v.v[0] * v.v[0] + v.v[1] * v.v[1] + v.v[2] * v.v[2]);
}

void ClampDistance(vr::HmdVector3_t *position, const vr::HmdVector3_t &origin,
                   double maximum_distance) {
  vr::HmdVector3_t delta{{position->v[0] - origin.v[0],
                          position->v[1] - origin.v[1],
                          position->v[2] - origin.v[2]}};
  const double distance = Length(delta);
  if (distance <= maximum_distance || distance < 0.0001) return;
  const double scale = maximum_distance / distance;
  for (int i = 0; i < 3; ++i) position->v[i] = origin.v[i] + delta.v[i] * scale;
}

} // namespace

TrackingSolver::TrackingSolver(const DriverConfig &config) : config_(config) {
  ResetInitialPositionsLocked();
}

void TrackingSolver::ResetInitialPositionsLocked() {
  const float height = config_.wearer_height_m;
  const float half_hip_width = height * 0.095f;
  const float shoulder_width = height * 0.115f;
  const float arm_length = height * 0.365f;

  for (uint8_t id = 0; id < sensors_.size(); ++id) {
    auto &sensor = sensors_[id];
    switch (config_.RoleFor(id)) {
    case TrackerRole::Chest:
      sensor.initial_position = {{0.0f, height * 0.76f, 0.0f}};
      break;
    case TrackerRole::LeftFoot:
      sensor.initial_position = {{-half_hip_width, 0.0f, 0.0f}};
      break;
    case TrackerRole::RightFoot:
      sensor.initial_position = {{half_hip_width, 0.0f, 0.0f}};
      break;
    case TrackerRole::LeftWrist:
      sensor.initial_position = {{-shoulder_width - arm_length, height * 0.76f, 0.0f}};
      break;
    case TrackerRole::RightWrist:
      sensor.initial_position = {{shoulder_width + arm_length, height * 0.76f, 0.0f}};
      break;
    default:
      sensor.initial_position = {{0.0f, height * 0.5f, 0.0f}};
      break;
    }
    sensor.position = sensor.initial_position;
    sensor.velocity = {{0.0, 0.0, 0.0}};
  }
}

void TrackingSolver::BeginCalibration(std::chrono::steady_clock::time_point now) {
  std::lock_guard<std::mutex> lock(mutex_);
  calibration_active_ = true;
  calibrated_ = false;
  calibration_started_ = now;
  for (auto &sensor : sensors_) {
    sensor.calibration_w = 0.0;
    sensor.calibration_sum = {{0.0, 0.0, 0.0}};
    sensor.calibration_samples = 0;
  }
  DriverLog("T-pose calibration started. Hold still for two seconds.");
}

void TrackingSolver::FinishCalibrationLocked(
    std::chrono::steady_clock::time_point now) {
  if (!calibration_active_ ||
      std::chrono::duration<double>(now - calibration_started_).count() <
          kCalibrationSeconds)
    return;

  for (uint8_t id = 0; id < sensors_.size(); ++id) {
    if (config_.RoleFor(id) == TrackerRole::Unknown) continue;
    if (sensors_[id].calibration_samples < 20) {
      calibration_active_ = false;
      DriverLog("T-pose calibration failed: tracker %d (%s) did not provide enough samples.",
                id, TrackerRoleName(config_.RoleFor(id)));
      return;
    }
  }

  for (auto &sensor : sensors_) {
    if (sensor.calibration_samples == 0) continue;
    sensor.reference_rotation = Normalize(
        {sensor.calibration_w, sensor.calibration_sum.v[0],
         sensor.calibration_sum.v[1], sensor.calibration_sum.v[2]});
  }
  ResetInitialPositionsLocked();
  calibrated_ = true;
  calibration_active_ = false;
  DriverLog("T-pose calibration completed.");
}

void TrackingSolver::ApplyBodyConstraintsLocked() {
  int chest_id = -1;
  int left_foot_id = -1;
  int right_foot_id = -1;
  for (uint8_t id = 0; id < sensors_.size(); ++id) {
    if (!sensors_[id].has_sample) continue;
    switch (config_.RoleFor(id)) {
    case TrackerRole::Chest: chest_id = id; break;
    case TrackerRole::LeftFoot: left_foot_id = id; break;
    case TrackerRole::RightFoot: right_foot_id = id; break;
    default: break;
    }
  }

  vr::HmdVector3_t pelvis{{0.0f, config_.wearer_height_m * 0.52f, 0.0f}};
  if (left_foot_id >= 0 && right_foot_id >= 0) {
    pelvis.v[0] = (sensors_[left_foot_id].position.v[0] +
                   sensors_[right_foot_id].position.v[0]) * 0.5;
    pelvis.v[2] = (sensors_[left_foot_id].position.v[2] +
                   sensors_[right_foot_id].position.v[2]) * 0.5;
  }

  const double leg_reach = config_.wearer_height_m * 0.56;
  if (left_foot_id >= 0)
    ClampDistance(&sensors_[left_foot_id].position, pelvis, leg_reach);
  if (right_foot_id >= 0)
    ClampDistance(&sensors_[right_foot_id].position, pelvis, leg_reach);

  if (chest_id >= 0) {
    sensors_[chest_id].position.v[0] = pelvis.v[0];
    sensors_[chest_id].position.v[2] = pelvis.v[2];
    sensors_[chest_id].position.v[1] = config_.wearer_height_m * 0.76;
  }

  const double shoulder_offset = config_.wearer_height_m * 0.115;
  const double arm_reach = config_.wearer_height_m * 0.40;
  for (uint8_t id = 0; id < sensors_.size(); ++id) {
    const TrackerRole role = config_.RoleFor(id);
    if (role != TrackerRole::LeftWrist && role != TrackerRole::RightWrist)
      continue;
    vr::HmdVector3_t shoulder = pelvis;
    shoulder.v[1] = config_.wearer_height_m * 0.76;
    shoulder.v[0] += role == TrackerRole::LeftWrist ? -shoulder_offset : shoulder_offset;
    ClampDistance(&sensors_[id].position, shoulder, arm_reach);
  }
}

void TrackingSolver::UpdateSample(
    uint8_t id, float w, float x, float y, float z, float ax, float ay,
    float az, std::chrono::steady_clock::time_point received_at) {
  if (id >= sensors_.size()) return;
  if (!std::isfinite(w) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
      !std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az)) {
    DriverLog("Discarded IMU sample for tracker %d: non-finite values", id);
    return;
  }
  vr::HmdQuaternion_t incoming{w, x, y, z};
  const double magnitude = std::sqrt(Dot(incoming, incoming));
  if (!std::isfinite(magnitude) || magnitude < 0.5 || magnitude > 1.5) {
    DriverLog("Discarded invalid quaternion from tracker %d", id);
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  auto &sensor = sensors_[id];
  incoming = Normalize(incoming);

  if (calibration_active_) {
    if (sensor.calibration_samples > 0 && Dot(sensor.raw_rotation, incoming) < 0.0) {
      incoming.w = -incoming.w;
      incoming.x = -incoming.x;
      incoming.y = -incoming.y;
      incoming.z = -incoming.z;
    }
    sensor.calibration_w += incoming.w;
    sensor.calibration_sum.v[0] += incoming.x;
    sensor.calibration_sum.v[1] += incoming.y;
    sensor.calibration_sum.v[2] += incoming.z;
    ++sensor.calibration_samples;
  }

  double dt = 0.0;
  if (sensor.has_sample)
    dt = std::chrono::duration<double>(received_at - sensor.last_sample).count();
  sensor.last_sample = received_at;
  sensor.has_sample = true;
  sensor.raw_rotation = incoming;
  sensor.corrected_rotation = calibrated_
                                  ? Multiply(incoming, Inverse(sensor.reference_rotation))
                                  : incoming;

  if (!calibrated_ || dt <= 0.0 || dt > kMaxIntegrationSeconds) return;

  const vr::HmdVector3_t local_acceleration{{ax, ay, az}};
  const vr::HmdVector3_t acceleration =
      Rotate(sensor.corrected_rotation, local_acceleration);
  const double acceleration_magnitude = Length(acceleration);
  if (acceleration_magnitude < config_.stationary_accel_threshold) {
    if (sensor.stationary_since.time_since_epoch().count() == 0)
      sensor.stationary_since = received_at;
    const auto stationary_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        received_at - sensor.stationary_since).count();
    if (stationary_ms >= config_.stationary_window_ms) {
      sensor.velocity = {{0.0, 0.0, 0.0}};
      if (config_.RoleFor(id) == TrackerRole::LeftFoot ||
          config_.RoleFor(id) == TrackerRole::RightFoot)
        sensor.position.v[1] = 0.0;
    }
  } else {
    sensor.stationary_since = {};
  }

  // EXPERIMENTAL position integration with production-grade guards.
  // NOT validated full-body 6DoF tracking. Drift is expected.
  // Production-quality 6DoF requires external references.
  if (dt <= 0.0 || dt > kMaxIntegrationSeconds) {
    return;  // Skip bad time steps to prevent numerical explosion.
  }
  for (int axis = 0; axis < 3; ++axis) {
    const double next_velocity = sensor.velocity.v[axis] * 0.985 +
                                 acceleration.v[axis] * dt;
    if (!std::isfinite(next_velocity)) {
      sensor.velocity.v[axis] = 0.0;
      sensor.position.v[axis] = 0.0;
    } else {
      sensor.velocity.v[axis] = next_velocity;
      const double next_position = sensor.position.v[axis] + next_velocity * dt;
      if (std::isfinite(next_position)) {
        sensor.position.v[axis] = next_position;
      }
    }
  }
  ApplyBodyConstraintsLocked();
}

void TrackingSolver::RunFrame(std::chrono::steady_clock::time_point now) {
  std::lock_guard<std::mutex> lock(mutex_);
  FinishCalibrationLocked(now);
}

SolverPose TrackingSolver::GetPose(uint8_t id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (id >= sensors_.size()) return {};
  const auto &sensor = sensors_[id];
  SolverPose pose;
  pose.rotation = sensor.corrected_rotation;
  pose.position = sensor.position;
  pose.valid = sensor.has_sample;
  pose.calibrated = calibrated_;
  return pose;
}

bool TrackingSolver::IsCalibrated() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return calibrated_;
}
