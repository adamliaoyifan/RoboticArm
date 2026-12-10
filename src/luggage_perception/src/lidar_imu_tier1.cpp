#include "lidar_imu_tier1.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace luggage_lidar {
namespace {
constexpr double kDeg = 180. / 3.14159265358979323846;
double roundoff(double stamp) {
  return 4. * std::numeric_limits<double>::epsilon() * std::max(1., std::abs(stamp));
}
bool finite_vec(const Eigen::Vector3d& v) { return v.allFinite(); }
} // namespace

ImuTier1::ImuTier1(Tier1Config config) : config_(config) {
  if (!std::isfinite(config_.gate_deg_s) || !(config_.gate_deg_s > 0.) ||
      !std::isfinite(config_.static_window_s) || !(config_.static_window_s >= 1.) ||
      !std::isfinite(config_.static_joint_delta_rad) || !(config_.static_joint_delta_rad >= 0.) ||
      !std::isfinite(config_.gravity_unhealthy_deg) || !(config_.gravity_unhealthy_deg > 0.) ||
      !std::isfinite(config_.history_s) || !(config_.history_s > config_.static_window_s + 0.2))
    throw std::invalid_argument("INVALID_TIER1_CONFIG");
}

void ImuTier1::push_imu(const ImuSample& sample) {
  if (!std::isfinite(sample.stamp) || sample.stamp <= 0. ||
      !finite_vec(sample.gyro) || !finite_vec(sample.accel))
    throw std::runtime_error("INVALID_IMU_SAMPLE");
  std::lock_guard<std::mutex> lock(mutex_);
  if (!imu_.empty() && sample.stamp <= imu_.back().stamp)
    throw std::runtime_error("IMU_STAMP_NOT_MONOTONIC");
  imu_.push_back(sample);
  while (!imu_.empty() && imu_.front().stamp < sample.stamp - config_.history_s)
    imu_.pop_front();
}

void ImuTier1::push_joints(double stamp, const std::array<double, 6>& positions) {
  if (!std::isfinite(stamp) || stamp <= 0.) throw std::runtime_error("INVALID_JOINT_STAMP");
  for (double q : positions) if (!std::isfinite(q)) throw std::runtime_error("INVALID_JOINT_POSITION");
  std::lock_guard<std::mutex> lock(mutex_);
  if (!joints_.empty() && stamp <= joints_.back().stamp)
    throw std::runtime_error("JOINT_STAMP_NOT_MONOTONIC");
  joints_.push_back({stamp, positions});
  while (!joints_.empty() && joints_.front().stamp < stamp - config_.history_s)
    joints_.pop_front();
}

void ImuTier1::update_static(const Eigen::Vector3d& expected_up) {
  if (!finite_vec(expected_up) || expected_up.norm() < 0.5) return;
  std::lock_guard<std::mutex> lock(mutex_);
  if (imu_.empty() || joints_.empty()) return;
  const double window_end = std::min(imu_.back().stamp, joints_.back().stamp);
  const double window_begin = window_end - config_.static_window_s;
  if (imu_.front().stamp > window_begin || joints_.front().stamp > window_begin) return;
  std::array<double, 6> low{}, high{};
  bool joint_started = false;
  double previous_joint = 0.;
  size_t joint_count = 0;
  for (const auto& sample : joints_) {
    if (sample.stamp < window_begin || sample.stamp > window_end) continue;
    if (joint_started && sample.stamp - previous_joint > 0.05 + roundoff(sample.stamp)) return;
    previous_joint = sample.stamp;
    joint_started = true;
    ++joint_count;
    if (joint_count == 1) { low = high = sample.positions; continue; }
    for (size_t j = 0; j < 6; ++j) {
      low[j] = std::min(low[j], sample.positions[j]);
      high[j] = std::max(high[j], sample.positions[j]);
    }
  }
  if (joint_count < 2) return;
  for (size_t j = 0; j < 6; ++j)
    if (high[j] - low[j] > config_.static_joint_delta_rad) return;
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
  size_t imu_count = 0;
  double previous_imu = 0.;
  bool imu_started = false;
  for (const auto& sample : imu_) {
    if (sample.stamp < window_begin || sample.stamp > window_end) continue;
    if (imu_started && sample.stamp - previous_imu > 0.02 + roundoff(sample.stamp)) return;
    previous_imu = sample.stamp;
    imu_started = true;
    const double norm = sample.accel.norm();
    if (!(norm > 1e-6)) return;
    gyro += sample.gyro;
    gravity += sample.accel / norm;
    ++imu_count;
  }
  // Half of 200 Hz over the window: a sparse buffer is not a static estimate.
  if (imu_count < static_cast<size_t>(config_.static_window_s * 100.)) return;
  gyro /= static_cast<double>(imu_count);
  gravity.normalize();
  const Eigen::Vector3d up = expected_up.normalized();
  const double tilt = std::acos(std::clamp(gravity.dot(up), -1., 1.)) * kDeg;
  state_.bias_ready = true;
  state_.gyro_bias = gyro;
  state_.gravity_unit = gravity;
  state_.gravity_tilt_deg = tilt;
  state_.gravity_unhealthy = tilt > config_.gravity_unhealthy_deg;
}

Tier1State ImuTier1::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

Eigen::Vector3d ImuTier1::body_omega(const Eigen::Matrix3d& rotation_begin,
    const Eigen::Matrix3d& rotation_end, double dt) {
  if (!(dt > 1e-4) || !rotation_begin.allFinite() || !rotation_end.allFinite())
    return Eigen::Vector3d::Zero();
  Eigen::AngleAxisd delta(rotation_begin.transpose() * rotation_end);
  if (!std::isfinite(delta.angle()) || delta.angle() < 1e-12) return Eigen::Vector3d::Zero();
  return delta.axis() * (delta.angle() / dt);
}

SliceDecision ImuTier1::decide(double begin, double end, const Eigen::Vector3d& omega_fk) const {
  SliceDecision decision;
  if (!config_.enabled) return decision;
  if (!std::isfinite(begin) || !std::isfinite(end) || !finite_vec(omega_fk)) {
    decision.drop = true;
    decision.reason = "imu_gap";
    return decision;
  }
  if (end < begin) std::swap(begin, end);
  std::lock_guard<std::mutex> lock(mutex_);
  if (!state_.bias_ready) {
    decision.reason = "bias_pending";
    return decision;
  }
  if (end - begin < 1e-3) {
    const double mid = 0.5 * (begin + end);
    begin = mid - 0.0125;
    end = mid + 0.0125;
  }
  // A slice is hot if any sample exceeds the gate. Averaging would hide the
  // stop transient inside an otherwise quiet 25 ms window.
  double residual = 0.;
  size_t count = 0;
  for (const auto& sample : imu_) {
    if (sample.stamp < begin || sample.stamp > end) continue;
    residual = std::max(residual, (sample.gyro - state_.gyro_bias - omega_fk).norm() * kDeg);
    ++count;
  }
  if (count < 2) {
    decision.drop = true;
    decision.reason = "imu_gap";
    return decision;
  }
  decision.residual_deg_s = residual;
  if (residual > config_.gate_deg_s) {
    decision.drop = true;
    decision.reason = "rate";
    return decision;
  }
  decision.reason = "ok";
  return decision;
}
} // namespace luggage_lidar
