#include "lidar_admission_and_filter.hpp"
#include <yaml-cpp/yaml.h>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <algorithm>
namespace luggage_lidar {
namespace {
const Field* field(const CloudView& c,const std::string& name) {
  const Field* found=nullptr;
  for(const auto& f:c.fields) if(f.name==name) {
    if(found) throw std::runtime_error("DUPLICATE_FIELD");
    found=&f;
  }
  return found;
}
double number(const uint8_t* data,const Field& f) {
  if(f.datatype==7) {float v;std::memcpy(&v,data+f.offset,4);return v;}
  double v;std::memcpy(&v,data+f.offset,8);return v;
}
void check(const Field* f,size_t step,bool timestamp=false) {
  if(!f || f->count!=1 || (f->datatype!=8 && (timestamp || f->datatype!=7)) ||
      f->offset>step || (f->datatype==7?4u:8u)>step-f->offset)
    throw std::runtime_error("INVALID_POINT_LAYOUT");
}
}
Admission::Admission(AdmissionConfig config):config_(std::move(config)) {
  if(config_.point_timestamp_unit=="ns") timestamp_scale_=1e-9;
  else if(config_.point_timestamp_unit=="s") timestamp_scale_=1.;
  else throw std::invalid_argument("INVALID_POINT_TIMESTAMP_UNIT");
  if(!std::isfinite(config_.max_future_skew_s) || config_.max_future_skew_s<0.)
    throw std::invalid_argument("INVALID_FUTURE_SKEW");
  if(config_.frame.empty() || !std::isfinite(config_.max_age_s) || config_.max_age_s<=0 ||
      !std::isfinite(config_.min_range_m) || config_.min_range_m<0 ||
      !std::isfinite(config_.max_joint_velocity_rad_s) || config_.max_joint_velocity_rad_s<=0)
    throw std::invalid_argument("INVALID_ADMISSION_CONFIG");
}
Admitted Admission::decode(const CloudView& c) const {
  if(c.frame!=config_.frame) throw std::runtime_error("FRAME_MISMATCH");
  if(!std::isfinite(c.stamp) || c.stamp<=0.) throw std::runtime_error("INVALID_POINT_STAMP");
  if(c.bigendian || !c.point_step || c.width>c.row_step/c.point_step ||
      (c.height && c.row_step>c.size/c.height)) throw std::runtime_error("INVALID_POINT_LAYOUT");
  const auto x=field(c,"x"),y=field(c,"y"),z=field(c,"z"),time=field(c,"timestamp"),tag=field(c,"tag");
  check(x,c.point_step);check(y,c.point_step);check(z,c.point_step);
  if(time) check(time,c.point_step,true);
  if(tag && (tag->datatype!=2 || tag->count!=1 || tag->offset>=c.point_step)) throw std::runtime_error("INVALID_TAG_LAYOUT");
  Admitted result;result.has_timestamps=time!=nullptr;
  result.points.reserve(c.width*c.height);
  result.timing.begin=c.stamp; result.timing.end=c.stamp;
  for(size_t row=0;row<c.height;++row) for(size_t col=0;col<c.width;++col) {
    const auto data=c.data+row*c.row_step+col*c.point_step;
    const double stamp=time?number(data,*time)*timestamp_scale_:c.stamp;
    if(!std::isfinite(stamp) || stamp<=0) throw std::runtime_error("INVALID_POINT_STAMP");
    result.timing.begin=std::min(result.timing.begin,stamp);
    result.timing.end=std::max(result.timing.end,stamp);
    result.timing.acquisition_stamps.push_back(stamp);
    Eigen::Vector3d point(number(data,*x),number(data,*y),number(data,*z));
    const uint8_t flags=tag?data[tag->offset]:0;
    if(!point.allFinite() || point.squaredNorm()==0. || point.norm()<config_.min_range_m ||
       (config_.filter_livox_tag && (flags&config_.tag_reject_mask))) {++result.filtered;continue;}
    result.points.push_back({point,stamp,row*c.width+col,flags});
  }
  return result;
}
void Admission::commit(double stamp) {
  if(!std::isfinite(stamp) || stamp<=last_stamp_) throw std::runtime_error("STAMP_NOT_MONOTONIC");
  last_stamp_=stamp;
}
Admitted Admission::process(const CloudView& c,double now,const JointHistory& joints) {
  auto result=decode(c);
  if(c.stamp<=last_stamp_) throw std::runtime_error("STAMP_NOT_MONOTONIC");
  if(!std::isfinite(now) || c.stamp>now+config_.max_future_skew_s || now-c.stamp>config_.max_age_s)
    throw std::runtime_error("STALE_CLOUD");
  for(double stamp:result.timing.acquisition_stamps)
    if(stamp>now+config_.max_future_skew_s || now-stamp>config_.max_age_s)
      throw std::runtime_error("INVALID_POINT_STAMP");
  const double begin=result.timing.begin,end=result.timing.end;
  if(config_.require_settled) {
    if(joints.delta(c.stamp-.5,end)>=.01) throw std::runtime_error("ROBOT_NOT_SETTLED");
    joints.velocity(c.stamp-.5,end);
  } else if(joints.velocity(begin,end)>config_.max_joint_velocity_rad_s)
    throw std::runtime_error("ROBOT_VELOCITY_EXCEEDED");
  return result;
}
StructureTerminal::StructureTerminal(const std::string& path,const std::string& frame,
    const std::string& geometry,const std::string& mount) {
  const auto root=YAML::LoadFile(path);
  if(root["schema"].as<int>()!=2 || !root["reviewed"].as<bool>() || geometry.empty() || mount.empty() ||
      root["geometry_hash"].as<std::string>()!=geometry || root["sensor_mount_id"].as<std::string>()!=mount ||
      root["frame"].as<std::string>()!=frame || root["calibration_id"].as<std::string>().empty())
    throw std::runtime_error("STRUCTURE_CALIBRATION_BINDING_MISMATCH");
  auto vec=[](const YAML::Node& n) { if(n.size()!=3) throw std::runtime_error("INVALID_PLANE");return Eigen::Vector3d(n[0].as<double>(),n[1].as<double>(),n[2].as<double>()); };
  for(const auto& p:root["planes"]) {
    Plane plane{vec(p["normal"]),vec(p["bounds_min"]),vec(p["bounds_max"]),p["offset_m"].as<double>(),
      p["residual_min_m"].as<double>(),p["residual_max_m"].as<double>(),p["range_m"][0].as<double>(),p["range_m"][1].as<double>()};
    if(!plane.normal.allFinite() || std::abs(plane.normal.norm()-1)>1e-8 ||
        !plane.low.allFinite() || !plane.high.allFinite() || (plane.low.array()>plane.high.array()).any() ||
        !std::isfinite(plane.offset) || !std::isfinite(plane.residual_low) || !std::isfinite(plane.residual_high) ||
        plane.residual_low>plane.residual_high || !std::isfinite(plane.range_low) || !std::isfinite(plane.range_high) ||
        plane.range_low<0 || plane.range_low>plane.range_high) throw std::runtime_error("INVALID_PLANE");
    planes_.push_back(plane);
  }
  if(planes_.empty()) throw std::runtime_error("EMPTY_STRUCTURE_CALIBRATION");
}
bool StructureTerminal::classify(const Eigen::Vector3d& point,const Eigen::Vector3d& origin) const {
  for(const auto& p:planes_) {
    const double r=p.normal.dot(point)+p.offset,range=(point-origin).norm();
    if((point.array()>=p.low.array()).all() && (point.array()<=p.high.array()).all() &&
        r>=p.residual_low && r<=p.residual_high && range>=p.range_low && range<=p.range_high) return true;
  }
  return false;
}
} // namespace luggage_lidar
