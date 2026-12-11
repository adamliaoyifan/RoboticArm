#pragma once
#include "luggage_decision_core/scene_owner.hpp"

namespace luggage_decision_core {
struct PhaseScenes {
  std::array<moveit_msgs::msg::PlanningScene,3> messages;
  std::array<std::unique_ptr<SceneOwner>,3> owners;
};
PhaseScenes build_phase_scenes(const SceneOwner&, const Box&, const Binding&, const Pose& world_from_container);
}  // namespace luggage_decision_core
