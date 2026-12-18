#pragma once
#include "luggage_decision_core/scene_owner.hpp"
#include "luggage_decision_core/deadline.hpp"

namespace luggage_decision_core {
struct IkResult {
  std::vector<Joints> solutions;
  std::size_t iterations=0;
  bool interrupted=false;
  std::string last_reason;
  Joints last_joints{};
  double position_error_m=INFINITY;
  double orientation_error_rad=INFINITY;
};
IkResult deterministic_ik(const SceneOwner&, const Pose&, const std::vector<Joints>& seeds,
                          const std::function<bool()>& more, double margin=.002, bool precise_contact=false);
struct TiltProof {
  bool certified=false;
  double maximum_observed_rad=0.;
  double maximum_upper_rad=0.;
  std::size_t intervals=0;
  std::string reason;
};
TiltProof prove_tilt_interval(const Joints&, const Joints&, const Pose& box_from_tool,
                             const std::function<Pose(const Joints&)>& fk,
                             const std::function<bool()>& more,
                             double limit_rad=10.*pi/180.);
struct MotionPath {
  std::vector<Joints> knots;
  bool complete=false;
  std::string reason;
  std::size_t ik_iterations=0;
  bool failure_recorded=false;
  Pose failure_target=Pose::Identity();
  Joints failure_seed{}, failure_state{};
  std::size_t opening_knot=0;  // zero is the always-kept start
  std::size_t failure_waypoint_index=0, failure_segment_index=0, failure_segment_count=0;
};
MotionPath constrained_tool_path(const SceneOwner&, const Joints& start,
                                 const std::vector<Pose>& world_tool_waypoints,
                                 const Pose& box_from_tool, bool loaded,
                                 const std::function<bool()>& more, double margin=.002, bool precise_contact=false);
MotionPath empty_alignment(const SceneOwner&, const Joints&, const Pose&,
                           const std::function<bool()>&, double margin=.002);
}  // namespace luggage_decision_core
