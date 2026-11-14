// A measured initial support datum need not equal the configured support top.
// Initial model overlap permits only non-worsening departure. Shared by local
// proposals and final sampled
// validation; no scene mutation or simulator data. All geometry is in metres.
#pragma once
#include "luggage_msgs/msg/pickup_departure_v2.hpp"
#include <moveit_msgs/msg/planning_scene.hpp>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace luggage_planning {

class PickupDeparture {
public:
  // Arithmetic geometry comparisons only; not an uncertainty or process margin.
  static constexpr double epsilon = 1e-7;
  using Descriptor = luggage_msgs::msg::PickupDepartureV2;

  static Eigen::Isometry3d transform(const geometry_msgs::msg::Pose& p,
                                     bool unset_identity = false) {
    Eigen::Quaterniond q(p.orientation.w, p.orientation.x,
                         p.orientation.y, p.orientation.z);
    if (unset_identity && q.squaredNorm() == 0.) q = Eigen::Quaterniond::Identity();
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.translation() = Eigen::Vector3d(p.position.x,p.position.y,p.position.z);
    if (!q.coeffs().allFinite() || std::abs(q.squaredNorm()-1.)>1e-6 ||
        !t.matrix().allFinite()) throw std::invalid_argument("PICKUP_SUPPORT_INVALID_POSE");
    t.linear() = q.toRotationMatrix();
    return t;
  }

  PickupDeparture(const Descriptor& descriptor,
      const moveit_msgs::msg::PlanningScene& scene,
      const std::array<double,3>& envelope_dimensions,
      const Eigen::Isometry3d& tool_from_envelope)
      : descriptor_(descriptor), tool_from_nominal_(transform(descriptor.tool_from_nominal_box)),
        tool_from_envelope_(tool_from_envelope),
        nominal_(vertices(descriptor.nominal_dimensions_wdh)),
        envelope_(vertices(envelope_dimensions)) {
    if (descriptor.support_object_id.empty() || scene.is_diff)
      throw std::invalid_argument("PICKUP_SUPPORT_BINDING_REQUIRED");
    const moveit_msgs::msg::CollisionObject* support = nullptr;
    for (const auto& object : scene.world.collision_objects) {
      if (object.id != descriptor.support_object_id) continue;
      if (support) throw std::invalid_argument("PICKUP_SUPPORT_DUPLICATE");
      support = &object;
    }
    if (!support || support->header.frame_id!="world" || support->operation!=support->ADD ||
        support->primitives.size()!=1 || support->primitive_poses.size()!=1 ||
        !support->meshes.empty() || !support->planes.empty() ||
        support->primitives[0].type!=support->primitives[0].BOX ||
        support->primitives[0].dimensions.size()!=3)
      throw std::invalid_argument("PICKUP_SUPPORT_WORLD_BOX_REQUIRED");
    const auto& dimensions = support->primitives[0].dimensions;
    for (double d : dimensions) if (!std::isfinite(d) || d<=0)
      throw std::invalid_argument("PICKUP_SUPPORT_INVALID_DIMENSIONS");
    half_ = Eigen::Vector3d(dimensions[0], dimensions[1], dimensions[2])/2.;
    support_from_world_ = (transform(support->pose,true) *
        transform(support->primitive_poses[0],true)).inverse();
    if (!tool_from_envelope_.matrix().allFinite())
      throw std::invalid_argument("PICKUP_SUPPORT_INVALID_ATTACHMENT");
    const auto envelope_from_nominal = tool_from_envelope_.inverse()*tool_from_nominal_;
    for (const auto& vertex : nominal_) {
      const Eigen::Vector3d p=envelope_from_nominal*vertex;
      for (int j=0;j<3;++j) if (std::abs(p[j])>envelope_dimensions[j]/2.+epsilon)
        throw std::invalid_argument("PICKUP_SUPPORT_ENVELOPE_BINDING_MISMATCH");
    }
    const auto start=transform(descriptor.world_from_start_tool);
    const auto finish=transform(descriptor.world_from_finish_tool);
    const Eigen::Vector3d lift=finish.translation()-start.translation();
    const Eigen::Vector3d outward=-start.linear().col(2);
    const double length=lift.dot(outward);
    if (length<=epsilon || (lift-length*outward).norm()>epsilon ||
        (start.linear()-finish.linear()).norm()>epsilon ||
        (support_from_world_.linear()*lift).z()<=epsilon)
      throw std::invalid_argument("PICKUP_SUPPORT_OUTWARD_LIFT_REQUIRED");
    const auto initial_nominal=extent(start,tool_from_nominal_,nominal_);
    if (initial_nominal.upper.z()<=half_.z()+epsilon || !inside(initial_nominal))
      throw std::invalid_argument("PICKUP_SUPPORT_NOMINAL_NOT_SUPPORTED");
    initial_heights_=heights(start);
    if (clearance(finish)<=epsilon)
      throw std::invalid_argument("PICKUP_SUPPORT_FINISH_NOT_CLEAR");
  }

  // Stateless: IK callbacks explore unordered trial states. This predicate must
  // not mark a trial as an irreversible departure in a different IK branch.
  bool permits(const Eigen::Isometry3d& world_from_tool) const {
    if (!world_from_tool.matrix().allFinite()) return false;
    if (clearance(world_from_tool)>epsilon) return true;
    const auto nominal=extent(world_from_tool,tool_from_nominal_,nominal_);
    const auto current=heights(world_from_tool);
    for (size_t i=0;i<current.size();++i)
      if (current[i]<initial_heights_[i]-epsilon) return false;
    return inside(nominal);
  }

  // Ordered complete-path validation, separate from stateless IK trials.
  bool observe(const Eigen::Isometry3d& world_from_tool) {
    if (!permits(world_from_tool)) return false;
    const bool clear=clearance(world_from_tool)>epsilon;
    if (departed_ && !clear) return false;
    if (!clear) {
      const auto current=heights(world_from_tool);
      if (observed_) for (size_t i=0;i<current.size();++i)
        if (current[i]<previous_heights_[i]-epsilon) return false;
      previous_heights_=current;
      observed_=true;
    }
    departed_=departed_ || clear;
    return true;
  }
  bool finished() const { return departed_; }
  bool overlap(const Eigen::Isometry3d& world_from_tool) const {
    return clearance(world_from_tool)<=epsilon;
  }
  double clearance(const Eigen::Isometry3d& world_from_tool) const {
    return extent(world_from_tool,tool_from_envelope_,envelope_).lower.z()-half_.z();
  }
  const std::string& support_id() const { return descriptor_.support_object_id; }

private:
  // Compare each fixed local vertex, not only the minimum: a rotation can
  // lower a different corner while preserving the overall minimum clearance.
  std::array<double,16> heights(const Eigen::Isometry3d& world_from_tool) const {
    std::array<double,16> result;
    const auto nominal_pose=support_from_world_*world_from_tool*tool_from_nominal_;
    const auto envelope_pose=support_from_world_*world_from_tool*tool_from_envelope_;
    for (size_t i=0;i<nominal_.size();++i) result[i]=(nominal_pose*nominal_[i]).z();
    for (size_t i=0;i<envelope_.size();++i) result[i+nominal_.size()]=(envelope_pose*envelope_[i]).z();
    return result;
  }
  struct Extent { Eigen::Vector3d lower,upper; };
  static std::vector<Eigen::Vector3d> vertices(const std::array<double,3>& dimensions) {
    for (double d:dimensions) if (!std::isfinite(d) || d<=0)
      throw std::invalid_argument("PICKUP_SUPPORT_INVALID_DIMENSIONS");
    std::vector<Eigen::Vector3d> result;
    for (int x:{-1,1}) for (int y:{-1,1}) for (int z:{-1,1})
      result.emplace_back(x*dimensions[0]/2.,y*dimensions[1]/2.,z*dimensions[2]/2.);
    return result;
  }
  Extent extent(const Eigen::Isometry3d& world_from_tool,
      const Eigen::Isometry3d& tool_from_box,
      const std::vector<Eigen::Vector3d>& points) const {
    const auto pose=support_from_world_*world_from_tool*tool_from_box;
    Extent out{Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()),
               Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity())};
    for (const auto& vertex:points) {
      const Eigen::Vector3d p=pose*vertex;
      out.lower=out.lower.cwiseMin(p);out.upper=out.upper.cwiseMax(p);
    }
    return out;
  }
  bool inside(const Extent& value) const {
    return value.lower.x()>=-half_.x()-epsilon && value.upper.x()<=half_.x()+epsilon &&
           value.lower.y()>=-half_.y()-epsilon && value.upper.y()<=half_.y()+epsilon;
  }
  Descriptor descriptor_;
  Eigen::Isometry3d support_from_world_,tool_from_nominal_,tool_from_envelope_;
  Eigen::Vector3d half_;
  std::vector<Eigen::Vector3d> nominal_,envelope_;
  std::array<double,16> initial_heights_{},previous_heights_{};
  bool observed_{false};
  bool departed_{false};
};
} // namespace luggage_planning
