#pragma once
#include "luggage_decision_core/clearance_bounds.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <luggage_msgs/msg/pickup_departure_v2.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <optional>

namespace luggage_planning { class PickupDeparture; }
namespace luggage_decision_core {
struct StateCheck {
  bool valid = false;
  double tool_arm_raw_minimum_m = -INFINITY;
  std::string reason;
};
struct SceneCheckCounters {
  // Sum of check() body wall time, including early rejects and exceptions;
  // excludes mutex wait and separate FK/Jacobian queries.
  double check_wall_s = 0.;
  std::size_t boolean_queries = 0;
  std::size_t tolerant_queries = 0;
  std::size_t exact_distance_queries = 0;
  std::size_t distance_bound_hits = 0;
};

// A diagnostic request spans many phase owners. Keep its timing separate from
// the scene generation's counters and distance knot. Checks run synchronously
// on the dispatch thread, with geometry as the default stage.
class CheckBreakdown {
 public:
  struct Stage : SceneCheckCounters {
    std::size_t checks = 0, bounds_rejects = 0, distance_queries = 0, proof_attempts = 0;
    double bounds_s = 0., boolean_s = 0., proof_s = 0., distance_self_s = 0., tolerant_s = 0.;
    double exact_check_s = 0.;  // Whole checks that issued a distanceSelf query.
  };
  Stage endpoint, geometry, timed;
  CheckBreakdown();
  ~CheckBreakdown();
  CheckBreakdown(const CheckBreakdown&) = delete;
  CheckBreakdown& operator=(const CheckBreakdown&) = delete;

  using StageMember = Stage CheckBreakdown::*;
  class Scope {
   public:
    explicit Scope(StageMember stage);
    ~Scope();
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;
   private:
    StageMember previous_;
  };

 private:
  friend class SceneOwner;
  static thread_local CheckBreakdown* active_;
  CheckBreakdown* previous_;
  static thread_local StageMember current_;
};

class SceneOwner {
 public:
  SceneOwner(const std::string& urdf, const std::string& srdf);
  // Own exact bytes; no caller message or mutable PlanningScene escapes.
  bool acquire(const std::string& scene_cdr, const std::string& expected_sha,
               const std::string& model_sha, const std::string& observation_identity);
  // Bounded queries prove a distance lower bound; they do not report a global minimum.
  StateCheck check(const Joints&, double margin_m = .002, bool exact_distance = true) const;
  std::optional<WristReach> wrist_reach() const;
  Pose tool_pose(const Joints&) const;
  Eigen::MatrixXd jacobian(const Joints&) const;
  bool in_bounds(const Joints&) const;
  const moveit::core::RobotModelConstPtr& model() const { return model_; }
  const std::string& model_sha() const { return model_sha_; }
  const std::string& identity() const { return identity_; }
  std::size_t generation() const { return generation_; }
  std::size_t retained_wire_bytes() const { return raw_.size(); }
  moveit_msgs::msg::PlanningScene message() const;
  std::unique_ptr<SceneOwner> phase(const moveit_msgs::msg::PlanningScene&, const std::string& identity,
                                    double planning_margin_m = .002) const;
  // Search-only local mutation. Payload and attachment must have the same ID;
  // touch permission is restricted to the two existing target-contact links.
  std::unique_ptr<SceneOwner> payload_phase(const moveit_msgs::msg::CollisionObject&,
      const std::optional<moveit_msgs::msg::AttachedCollisionObject>&, const std::string& identity,
      double planning_margin_m = .002) const;
  std::unique_ptr<SceneOwner> alignment_phase(const std::string& pickup_object_id,
                                              double planning_margin_m = .002) const;
  std::unique_ptr<SceneOwner> lift_phase(const std::string& payload,
      const luggage_msgs::msg::PickupDepartureV2&) const;
  bool observe_lift(const Joints&, bool last_sample);
  bool has_attached_bodies() const;
  std::optional<Bounds> pedestal_bounds_world() const;
  SceneCheckCounters check_counters() const;
 private:
  explicit SceneOwner(const SceneOwner&, int);
  void initialize_model_queries();
  void reset_query_state();
  double endpoint_lower_bound(const Joints&) const;
  double path_lower_bound(const Joints&, const moveit::core::RobotState&) const;
  moveit::core::RobotState& set_scratch(const Joints&) const;
  moveit::core::RobotModelConstPtr model_;
  const moveit::core::JointModelGroup* group_ = nullptr;
  const moveit::core::LinkModel* tool_ = nullptr;
  // Requested planning reservation for protected tool/arm pairs; keys this
  // clone's proof caches. Independent 0 mm acceptance stays a caller choice.
  double planning_margin_m_ = .002;
  std::shared_ptr<luggage_planning::PickupDeparture> departure_;
  std::string lift_payload_;
  planning_scene::PlanningScenePtr scene_;
  moveit_msgs::msg::PlanningScene message_;
  using PlacedBoxPoses = std::map<std::string,geometry_msgs::msg::Pose>;
  std::shared_ptr<const PlacedBoxPoses> placed_box_poses_;
  collision_detection::AllowedCollisionMatrix tool_arm_pairs_;
  std::string model_sha_, identity_, raw_, observation_identity_;
  std::size_t generation_ = 0;
  mutable std::size_t next_phase_id_ = 0;
  Joints lower_bounds_, upper_bounds_;
  // Per protected pair, per joint point-motion coefficients in m/radian.
  std::array<Joints,24> pair_motion_bounds_{};
  Joints maximum_link_motion_{};
  mutable Joints attachment_motion_bound_{};
  bool motion_bound_available_ = false;
  bool attachment_bound_available_ = true;
  // Public state/FK/Jacobian queries serialize access to this owner's scratch
  // and knot. Phase owners have independent scratch, counters and certificates.
  mutable std::mutex query_mutex_;
  mutable std::unique_ptr<moveit::core::RobotState> scratch_;
  mutable std::optional<std::pair<Joints,double>> endpoint_knot_;
  clearance::Identity proof_identity_;
  bool path_bounds_available_ = false;
  mutable std::optional<clearance::StateBounds> path_bounds_;
  mutable SceneCheckCounters counters_;
};
}  // namespace luggage_decision_core
