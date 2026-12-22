#pragma once
#include "luggage_decision_core/scene_owner.hpp"

namespace luggage_decision_core {
geometry_msgs::msg::Pose pose_message(const Pose&);
struct PickupScenes {
  std::unique_ptr<SceneOwner> pickup, loaded;
};
PickupScenes build_pickup_scenes(const SceneOwner&, const Box&, const Contact&, double planning_margin_m);
std::unique_ptr<SceneOwner> build_placed_scene(const SceneOwner&, const Box&, const Binding&,
                                               const Pose& world_from_container, double planning_margin_m);
struct PhaseScenes {
  std::array<std::unique_ptr<SceneOwner>,3> owners;
  // Materialize only for the selected route or an independent audit.
  std::array<moveit_msgs::msg::PlanningScene,3> materialize_messages() const;
};
PhaseScenes build_phase_scenes(const SceneOwner&, const Box&, const Binding&, const Pose& world_from_container,
                               double planning_margin_m = .002);
}  // namespace luggage_decision_core
