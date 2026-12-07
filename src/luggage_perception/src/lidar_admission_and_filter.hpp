#pragma once
#include "lidar_fk_deskew.hpp"
#include <string>
namespace luggage_lidar {
struct Field { std::string name; size_t offset; uint8_t datatype; size_t count; };
struct CloudView {
  std::string frame;
  double stamp;
  bool bigendian;
  size_t width,height,point_step,row_step,size;
  const uint8_t* data;
  std::vector<Field> fields;
};
struct AdmissionConfig {
  std::string frame="livox_frame";
  std::string point_timestamp_unit="ns";
  double max_future_skew_s=.005;
  bool require_settled=true, filter_livox_tag=true;
  uint8_t tag_reject_mask=0x0f;
  double max_age_s=1., min_range_m=.1, max_joint_velocity_rad_s=1.5;
};
struct Admitted {
  std::vector<Point> points;
  bool has_timestamps=false;
  size_t filtered=0;
  ScanTiming timing;
};
class Admission {
 public:
  explicit Admission(AdmissionConfig config = {});
  // Decode preserves the acquisition interval even if every point is filtered.
  Admitted decode(const CloudView& cloud) const;
  // Validation is side-effect free. Commit only after the full output is prepared.
  void commit(double stamp);
  double timestamp_scale() const { return timestamp_scale_; }
  double required_begin(double header, const Admitted& scan) const {
    return config_.require_settled ? header-.5 : scan.timing.begin;
  }
  double max_future_skew_s() const { return config_.max_future_skew_s; }
  Admitted process(const CloudView& cloud, double now, const JointHistory& joints);
 private:
  AdmissionConfig config_;
  double last_stamp_=0.;
  double timestamp_scale_=1e-9;
};
// Explicitly reviewed, frame-bound multi-plane calibration. No object or gate is
// created when configuration is empty. Bounds and residuals are measured values.
class StructureTerminal {
 public:
  StructureTerminal(const std::string& path, const std::string& frame,
                    const std::string& geometry_hash, const std::string& mount_id);
  bool classify(const Eigen::Vector3d& point, const Eigen::Vector3d& origin) const;
 private:
  struct Plane {
    Eigen::Vector3d normal,low,high;
    double offset, residual_low,residual_high,range_low,range_high;
  };
  std::vector<Plane> planes_;
};
} // namespace luggage_lidar
