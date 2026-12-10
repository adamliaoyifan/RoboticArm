#pragma once
// Tier 1 IMU gate for one FK deskew slice. No ROS types.
// A slice is dropped only after a static window has latched gyro bias and
// any sample in the slice, minus that slice's rigid FK rate, exceeds the gate.
#include <Eigen/Geometry>
#include <array>
#include <deque>
#include <mutex>
#include <string>

namespace luggage_lidar {
struct ImuSample {
  double stamp = 0.;
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();
};
struct Tier1Config {
  bool enabled = false;
  double gate_deg_s = 5.;
  double static_window_s = 1.5;
  double static_joint_delta_rad = 0.002;
  double gravity_unhealthy_deg = 1.;
  double history_s = 2.5;
};
struct Tier1State {
  bool bias_ready = false;
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_unit = Eigen::Vector3d::UnitZ();
  double gravity_tilt_deg = 0.;
  bool gravity_unhealthy = false;
};
struct SliceDecision {
  bool drop = false;
  double residual_deg_s = 0.;
  // disabled, bias_pending, imu_gap, rate, ok
  const char* reason = "disabled";
};
class ImuTier1 {
 public:
  explicit ImuTier1(Tier1Config config = {});
  bool enabled() const { return config_.enabled; }
  void push_imu(const ImuSample& sample);
  void push_joints(double stamp, const std::array<double, 6>& positions);
  // expected_up is root-frame +Z expressed in the lidar/IMU frame.
  void update_static(const Eigen::Vector3d& expected_up);
  Tier1State state() const;
  SliceDecision decide(double begin, double end, const Eigen::Vector3d& omega_fk) const;
  static Eigen::Vector3d body_omega(const Eigen::Matrix3d& rotation_begin,
      const Eigen::Matrix3d& rotation_end, double dt);
 private:
  struct JointSample { double stamp; std::array<double, 6> positions; };
  Tier1Config config_;
  mutable std::mutex mutex_;
  std::deque<ImuSample> imu_;
  std::deque<JointSample> joints_;
  Tier1State state_;
};
} // namespace luggage_lidar
