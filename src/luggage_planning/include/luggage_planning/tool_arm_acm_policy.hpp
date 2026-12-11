// Online fail-closed policy. Never repair a submitted scene or its identity.
#pragma once
#include <luggage_planning/tool_arm_acm_policy_links.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <stdexcept>
#include <string>

namespace luggage_planning {
inline void requireToolArmSelfCollisionChecked(const planning_scene::PlanningScene& scene) {
  const auto& acm = scene.getAllowedCollisionMatrix();
  const auto& model = scene.getRobotModel();
  for (const auto* tool : kToolCollisionLinks) {
    if (!model->hasLinkModel(tool)) continue;
    for (const auto* arm : kMovingArmCollisionLinks) {
      if (!model->hasLinkModel(arm)) continue;
      collision_detection::AllowedCollision::Type entry, effective, tool_default, arm_default;
      const bool explicit_pair = acm.getEntry(tool, arm, entry);
      const bool default_tool = acm.getDefaultEntry(tool, tool_default);
      const bool default_arm = acm.getDefaultEntry(arm, arm_default);
      const auto always = collision_detection::AllowedCollision::ALWAYS;
      // CONDITIONAL is the later-installed 1 mm predicate, not a blanket exemption.
      if ((explicit_pair && entry == always) ||
          (!explicit_pair && ((default_tool && tool_default == always) ||
                              (default_arm && arm_default == always))) ||
          (acm.getAllowedCollision(tool, arm, effective) && effective == always))
        throw std::invalid_argument(std::string("TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:") + tool + "/" + arm);
    }
  }
}
}  // namespace luggage_planning
