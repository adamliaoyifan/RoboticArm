#include "lidar_fk_deskew.hpp"
#include <moveit/robot_state/robot_state.h>
#include <geometric_shapes/body_operations.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace luggage_lidar {
namespace {
// Absolute epoch seconds have a finite ULP; allow only representation error.
double time_roundoff(double stamp) {
  return 4*std::numeric_limits<double>::epsilon()*std::max(1.,std::abs(stamp));
}
}

void JointHistory::push(JointSample sample) {
  if (!std::isfinite(sample.stamp) || sample.stamp <= 0 ||
      (!samples_.empty() && sample.stamp <= samples_.back().stamp))
    throw std::runtime_error("JOINT_STAMP_NOT_MONOTONIC");
  for (double q : sample.positions) if (!std::isfinite(q)) throw std::runtime_error("INVALID_JOINT_POSITION");
  samples_.push_back(sample);
  while (!samples_.empty() && samples_.front().stamp < sample.stamp - 1.) samples_.pop_front();
}
bool JointHistory::brackets(double begin, double end) const {
  return std::isfinite(begin) && std::isfinite(end) && begin <= end &&
      !samples_.empty() && samples_.front().stamp <= begin && samples_.back().stamp >= end;
}
Joints JointHistory::at(double stamp) const {
  if (!brackets(stamp, stamp)) throw std::runtime_error("JOINT_GAP");
  auto hi = std::lower_bound(samples_.begin(), samples_.end(), stamp,
      [](const auto& s, double t) { return s.stamp < t; });
  if (hi->stamp == stamp) return hi->positions;
  const auto& lo = *std::prev(hi);
  // A missing 100 Hz/50 Hz segment is not permission to interpolate arbitrary gaps.
  if (hi->stamp - lo.stamp > .05 + time_roundoff(stamp)) throw std::runtime_error("JOINT_GAP");
  Joints q;
  const double alpha = (stamp - lo.stamp) / (hi->stamp - lo.stamp);
  for (size_t j=0; j<6; ++j) q[j] = lo.positions[j] + alpha*(hi->positions[j]-lo.positions[j]);
  return q;
}
double JointHistory::delta(double begin, double end) const {
  auto low = at(begin), high = low;
  auto include = [&](const Joints& q) {
    for (size_t j=0;j<6;++j) { low[j]=std::min(low[j],q[j]); high[j]=std::max(high[j],q[j]); }
  };
  include(at(end));
  for (const auto& s:samples_) if (s.stamp>begin && s.stamp<end) include(s.positions);
  double result=0.;
  for (size_t j=0;j<6;++j) result=std::max(result,high[j]-low[j]);
  return result;
}
double JointHistory::velocity(double begin, double end) const {
  if (samples_.size()<2 || !brackets(begin,end)) throw std::runtime_error("JOINT_GAP");
  double result=0.;
  size_t intervals=0;
  for (size_t i=1;i<samples_.size();++i) {
    const auto& a=samples_[i-1]; const auto& b=samples_[i];
    if (b.stamp<begin || a.stamp>end) continue;
    ++intervals;
    if (b.stamp-a.stamp>.05+time_roundoff(b.stamp)) throw std::runtime_error("JOINT_GAP");
    for(size_t j=0;j<6;++j) result=std::max(result,std::abs(b.positions[j]-a.positions[j])/(b.stamp-a.stamp));
  }
  if(intervals==0) throw std::runtime_error("JOINT_GAP");
  return result;
}
struct FkDeskew::Impl {
  struct Body {
    const moveit::core::LinkModel* link;
    size_t index;
    std::unique_ptr<bodies::Body> shape; // Permanently Identity; primitives carry padding, meshes use face-normal planes.
    Eigen::Vector3d local_center, aabb_min, aabb_max, sphere_center_sensor;
    double radius_sq;
    Eigen::Isometry3d local_from_sensor;
    std::vector<double> nx, ny, nz, rmax;
    bool contains(const Eigen::Vector3d& sensor_point) const {
      if ((sensor_point-sphere_center_sensor).squaredNorm()>radius_sq) return false;
      const Eigen::Vector3d p=local_from_sensor*sensor_point;
      if ((p.array()<aabb_min.array()).any() || (p.array()>aabb_max.array()).any()) return false;
      if (nx.empty()) return shape->containsPoint(p);
      for (size_t start=0;start<nx.size();start+=8) {
        bool outside=false;
        for (size_t k=start;k<std::min(start+8,nx.size());++k) {
          const double dot=nx[k]*p.x()+ny[k]*p.y()+nz[k]*p.z();
          outside |= dot>rmax[k];
        }
        if (outside) return false;
      }
      return true;
    }
  };
  moveit::core::RobotState state;
  std::string sensor;
  const moveit::core::LinkModel* sensor_link = nullptr;
  std::array<int, 6> joint_indices{};
  DeskewConfig config;
  std::vector<Body> bodies;
  Impl(moveit::core::RobotModelPtr model, std::string frame, DeskewConfig cfg)
      : state(model), sensor(std::move(frame)), config(cfg) {
    if (!model->hasLinkModel(sensor)) throw std::runtime_error("UNKNOWN_LIDAR_FRAME");
    sensor_link = model->getLinkModel(sensor);
    for (int i=1;i<=6;++i) {
      const std::string joint_name = "elfin_joint"+std::to_string(i);
      if (!model->hasJointModel(joint_name))
        throw std::runtime_error("SIX_ELFIN_JOINTS_REQUIRED");
      joint_indices[i-1] = model->getVariableIndex(joint_name);
    }
    if (!std::isfinite(cfg.static_joint_delta_rad) || !std::isfinite(cfg.max_slice_duration_ms) ||
        !std::isfinite(cfg.max_slice_origin_travel_m) || !std::isfinite(cfg.padding_m) || !std::isfinite(cfg.payload_padding_m) ||
        !(cfg.static_joint_delta_rad>=0.) || !(cfg.max_slice_duration_ms>0.) ||
        !(cfg.max_slice_origin_travel_m>0.) || !(cfg.padding_m>=0.) || !(cfg.payload_padding_m>=0.))
      throw std::invalid_argument("INVALID_DESKEW_CONFIG");
    state.setToDefaultValues();
    for (const auto* link:model->getLinkModelsWithCollisionGeometry())
      for(size_t i=0;i<link->getShapes().size();++i) {
        std::unique_ptr<bodies::Body> body(bodies::createBodyFromShape(link->getShapes()[i].get()));
        body->setPose(Eigen::Isometry3d::Identity());
        Body cached;
        cached.link=link; cached.index=i; cached.shape=std::move(body);
        const auto* mesh=dynamic_cast<const bodies::ConvexMesh*>(cached.shape.get());
        if (mesh && !mesh->getPlanes().empty()) {
          // geometric_shapes::ConvexMesh::setPadding extrudes vertices radially
          // from the mesh centroid, which shrinks normal padding to ~8-12% on
          // elongated links (elfin_link2/3) and thin plates. Offset every unit
          // face plane outward by padding_m and bound by the padded sphere and
          // AABB so every point within Euclidean distance <= padding_m is masked.
          cached.shape->setPadding(0.);
          bodies::BoundingSphere sphere;
          cached.shape->computeBoundingSphere(sphere);
          cached.local_center=sphere.center;
          const double padded_radius=sphere.radius+cfg.padding_m;
          cached.radius_sq=padded_radius*padded_radius;
          bodies::AABB aabb;
          cached.shape->computeBoundingBox(aabb);
          cached.aabb_min=aabb.min().array()-cfg.padding_m-1e-6;
          cached.aabb_max=aabb.max().array()+cfg.padding_m+1e-6;
          for (const auto& plane:mesh->getPlanes()) {
            const Eigen::Vector3d normal=plane.head<3>();
            const double norm=normal.norm();
            if (!(norm>0.) || !std::isfinite(norm)) continue;
            const Eigen::Vector3d unit=normal/norm;
            cached.nx.push_back(unit.x());
            cached.ny.push_back(unit.y());
            cached.nz.push_back(unit.z());
            cached.rmax.push_back(-plane[3]/norm+cfg.padding_m+1e-9);
          }
          if (cached.nx.empty()) {
            cached.shape->setPadding(cfg.padding_m);
            cached.shape->computeBoundingSphere(sphere);
            cached.local_center=sphere.center;
            cached.radius_sq=sphere.radius*sphere.radius;
            cached.shape->computeBoundingBox(aabb);
            cached.aabb_min=aabb.min().array()-1e-6;
            cached.aabb_max=aabb.max().array()+1e-6;
          }
        } else {
          cached.shape->setPadding(cfg.padding_m);
          bodies::BoundingSphere sphere;
          cached.shape->computeBoundingSphere(sphere);
          cached.local_center=sphere.center; cached.radius_sq=sphere.radius*sphere.radius;
          bodies::AABB aabb;
          cached.shape->computeBoundingBox(aabb);
          cached.aabb_min=aabb.min().array()-1e-6;
          cached.aabb_max=aabb.max().array()+1e-6;
        }
        bodies.push_back(std::move(cached));
      }
    std::sort(bodies.begin(),bodies.end(),[](const Body& a,const Body& b) {
      const auto* am=dynamic_cast<const bodies::ConvexMesh*>(a.shape.get());
      const auto* bm=dynamic_cast<const bodies::ConvexMesh*>(b.shape.get());
      return (am ? am->getPlanes().size() : 0)<(bm ? bm->getPlanes().size() : 0);
    });
  }
  void set_joints(const Joints& q) {
    for (int j=0;j<6;++j) state.setVariablePosition(joint_indices[j],q[j]);
  }
  // Link-only FK for slice origin-travel checks and reference frames (no collision bodies needed).
  Eigen::Isometry3d fk_sensor_only(const Joints& q) {
    set_joints(q);
    state.updateLinkTransforms();
    return state.getGlobalLinkTransform(sensor_link);
  }
  // Full update including collision body transforms for 1 ms self-mask buckets.
  Eigen::Isometry3d fk(const Joints& q) {
    set_joints(q);
    state.update();
    return state.getGlobalLinkTransform(sensor_link);
  }
};
FkDeskew::FkDeskew(moveit::core::RobotModelPtr model, std::string sensor, DeskewConfig config)
    : impl_(std::make_unique<Impl>(std::move(model),std::move(sensor),config)) {}
FkDeskew::~FkDeskew() = default;
DeskewResult FkDeskew::process(const std::vector<Point>& points, double stamp, bool timed,
    const JointHistory& joints, const std::function<Payload(double)>& payload_at,
    const ScanTiming* timing) {
  auto& impl=*impl_;
  double begin=stamp,end=stamp;
  if(timed && !points.empty()) {
    begin=end=points.front().stamp;
    for(const auto& p:points) {
      if(!std::isfinite(p.stamp)) throw std::runtime_error("INVALID_POINT_STAMP");
      begin=std::min(begin,p.stamp); end=std::max(end,p.stamp);
    }
  }
  if(timing) {
    begin=std::min(begin,timing->begin); end=std::max(end,timing->end);
  }
  if(!std::isfinite(begin) || !std::isfinite(end) || begin>end)
    throw std::runtime_error("INVALID_POINT_STAMP");
  if (!joints.brackets(begin,end)) throw std::runtime_error("JOINT_GAP");
  joints.velocity(begin,end); // Validate every adjacent segment, including empty buckets.
  // Barrier checks cover the raw interval, including filtered and empty scans.
  auto check_payload=[&](double t) {
    if(payload_at(t).mode==1) throw std::runtime_error("PAYLOAD_PENDING");
  };
  check_payload(begin); check_payload(end);
  for(double offset=.001; offset<end-begin; offset+=.001) check_payload(begin+offset);
  if(timing) for(double t:timing->acquisition_stamps) check_payload(t);
  // Check every acquisition state before any output is returned.
  for(const auto& p:points) if(payload_at(timed?p.stamp:stamp).mode==1)
    throw std::runtime_error("PAYLOAD_PENDING");
  const bool moving=timed && impl.config.enabled && joints.delta(begin,end)>=impl.config.static_joint_delta_rad;
  struct Interval { double begin,end; };
  std::vector<Interval> intervals{{moving?begin:stamp,moving?end:stamp}};
  if(moving) {
    for(size_t i=0;i<intervals.size();) {
      const auto range=intervals[i];
      const auto origin=impl.fk_sensor_only(joints.at((range.begin+range.end)/2)).translation().eval();
      double shift=0.;
      const int steps=std::max(1,int(std::ceil((range.end-range.begin)/.001)));
      for(int k=0;k<=steps;++k) shift=std::max(shift,
          (impl.fk_sensor_only(joints.at(range.begin+(range.end-range.begin)*k/steps)).translation()-origin).norm());
      if ((range.end-range.begin)*1000>impl.config.max_slice_duration_ms+1000*time_roundoff(range.end) ||
          shift>impl.config.max_slice_origin_travel_m) {
        if(intervals.size()==4) throw std::runtime_error("SLICE_LIMIT_EXCEEDED duration_ms="+std::to_string((range.end-range.begin)*1000)+" origin_shift_m="+std::to_string(shift));
        const double mid=(range.begin+range.end)/2;
        intervals[i]={range.begin,mid}; intervals.insert(intervals.begin()+i+1,{mid,range.end});
      } else ++i;
    }
  }
  DeskewResult result;
  for(size_t s=0;s<intervals.size();++s) {
    const auto range=intervals[s]; const double mid=(range.begin+range.end)/2;
    const auto reference=impl.fk_sensor_only(joints.at(mid));
    Slice slice{mid,moving,{},range.begin,range.end};
    const size_t count=moving?std::max(1,int(std::ceil((range.end-range.begin-time_roundoff(range.end))/.001))):1;
    std::vector<std::vector<const Point*>> buckets(count);
    for(const auto& p:points) {
      if(moving && (p.stamp<range.begin || (s+1<intervals.size()?p.stamp>=range.end:p.stamp>range.end))) continue;
      const size_t b=moving?std::min(count-1,size_t(std::max(0.,(p.stamp-range.begin)/.001))):0;
      buckets[b].push_back(&p);
    }
    for(size_t b=0;b<count;++b) {
      if(buckets[b].empty()) continue;
      const double time=moving?std::min(range.end,range.begin+(b+.5)*.001):stamp;
      const auto sensor_pose=impl.fk(joints.at(time)); ++result.fk_buckets;
      result.max_origin_shift_m=std::max(result.max_origin_shift_m,(sensor_pose.translation()-reference.translation()).norm());
      const auto payload=payload_at(time);
      if(payload.mode==1) throw std::runtime_error("PAYLOAD_PENDING");
      Eigen::Isometry3d box_from_sensor=Eigen::Isometry3d::Identity();
      if(payload.mode==2) {
        if(!impl.state.getRobotModel()->hasLinkModel(payload.tool_frame)) throw std::runtime_error("UNKNOWN_PAYLOAD_FRAME");
        box_from_sensor=(impl.state.getGlobalLinkTransform(payload.tool_frame)*payload.tool_box).inverse()*sensor_pose;
      }
      for(auto& body:impl.bodies) {
        const Eigen::Isometry3d sensor_from_local=
            sensor_pose.inverse()*impl.state.getCollisionBodyTransform(body.link,body.index);
        body.sphere_center_sensor=sensor_from_local*body.local_center;
        body.local_from_sensor=sensor_from_local.inverse();
      }
      const Eigen::Isometry3d to_reference=reference.inverse()*sensor_pose;
      for(const auto* point:buckets[b]) {
        bool inside=false;
        for(const auto& body:impl.bodies) if(body.contains(point->xyz)) {inside=true;break;}
        if(inside) {++result.robot_removed;continue;}
        if(payload.mode==2 && ((box_from_sensor*point->xyz).cwiseAbs().array()<=payload.half_size.array()+impl.config.payload_padding_m).all()) {++result.payload_removed;continue;}
        auto output=*point;
        if(moving) output.xyz=to_reference*point->xyz;
        slice.points.push_back(output);
      }
    }
    result.slices.push_back(std::move(slice));
  }
  return result;
}
} // namespace luggage_lidar
