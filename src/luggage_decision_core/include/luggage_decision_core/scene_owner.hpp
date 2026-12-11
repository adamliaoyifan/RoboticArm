#pragma once
#include "luggage_decision_core/types.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <memory>

namespace luggage_decision_core {
struct StateCheck {
  bool valid = false;
  double tool_arm_raw_minimum_m = -INFINITY;
  std::string reason;
};
class SceneOwner {
 public:
  SceneOwner(const std::string& urdf, const std::string& srdf);
  // Own exact bytes; no caller message or mutable PlanningScene escapes.
  bool acquire(const std::string& scene_cdr, const std::string& expected_sha,
               const std::string& model_sha, const std::string& observation_identity);
  // Bounded queries prove a distance lower bound; they do not report a global minimum.
  StateCheck check(const Joints&, double margin_m = .002, bool exact_distance = true) const;
  Pose tool_pose(const Joints&) const;
  Eigen::MatrixXd jacobian(const Joints&) const;
  bool in_bounds(const Joints&) const;
  const moveit::core::RobotModelConstPtr& model() const { return model_; }
  const std::string& model_sha() const { return model_sha_; }
  const std::string& identity() const { return identity_; }
  std::size_t generation() const { return generation_; }
  std::size_t retained_wire_bytes() const { return raw_.size(); }
  moveit_msgs::msg::PlanningScene message() const;
  std::unique_ptr<SceneOwner> phase(const moveit_msgs::msg::PlanningScene&, const std::string& identity) const;
 private:
  SceneOwner(moveit::core::RobotModelConstPtr, std::string model_sha);
  moveit::core::RobotModelConstPtr model_;
  const moveit::core::JointModelGroup* group_ = nullptr;
  const moveit::core::LinkModel* tool_ = nullptr;
  planning_scene::PlanningScenePtr scene_;
  moveit_msgs::msg::PlanningScene message_;
  collision_detection::AllowedCollisionMatrix tool_arm_pairs_;
  std::string model_sha_, identity_, raw_, observation_identity_;
  std::size_t generation_ = 0;
};
}  // namespace luggage_decision_core
