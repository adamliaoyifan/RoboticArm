#pragma once
#include <Eigen/Geometry>
#include <moveit/robot_model/robot_model.h>
#include <array>
#include <deque>
#include <functional>
#include <memory>
#include <vector>

namespace luggage_lidar {
using Joints = std::array<double, 6>;
struct JointSample { double stamp; Joints positions; };
// Caller serializes access, or passes an immutable snapshot to cloud processing.
class JointHistory {
 public:
  void push(JointSample sample);
  Joints at(double stamp) const;
  double delta(double begin, double end) const;
  double velocity(double begin, double end) const;
  bool brackets(double begin, double end) const;
 private:
  std::deque<JointSample> samples_;
};
struct Point { Eigen::Vector3d xyz; double stamp; size_t source_index; uint8_t tag = 0; };
struct ScanTiming {
  double begin=0., end=0.;
  std::vector<double> acquisition_stamps;
};
struct Payload {
  int mode = 0;
  std::string tool_frame;
  Eigen::Isometry3d tool_box = Eigen::Isometry3d::Identity();
  Eigen::Vector3d half_size = Eigen::Vector3d::Zero();
};
struct DeskewConfig {
  bool enabled = true;
  double static_joint_delta_rad = .002;
  double max_slice_duration_ms = 25.;
  double max_slice_origin_travel_m = .005;
  double padding_m = 0.;
  double payload_padding_m = 0.;
};
struct Slice {
  double stamp;
  bool deskewed;
  std::vector<Point> points;
  double begin = 0.;
  double end = 0.;
};
struct DeskewResult {
  std::vector<Slice> slices;
  size_t robot_removed = 0, payload_removed = 0, fk_buckets = 0;
  double max_origin_shift_m = 0.;
};
class FkDeskew {
 public:
  FkDeskew(moveit::core::RobotModelPtr model, std::string sensor, DeskewConfig config = {});
  ~FkDeskew();
  DeskewResult process(const std::vector<Point>& points, double header_stamp,
      bool has_timestamps, const JointHistory& joints,
      const std::function<Payload(double)>& payload_at,
      const ScanTiming* timing = nullptr);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace luggage_lidar
