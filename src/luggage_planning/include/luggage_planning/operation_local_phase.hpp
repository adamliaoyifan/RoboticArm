#pragma once
#include "luggage_planning/operation_local_checker.hpp"
#include "luggage_msgs/srv/check_operation_local_phase_v1.hpp"

namespace luggage_planning::operation_local {
using PhaseService = luggage_msgs::srv::CheckOperationLocalPhaseV1;

inline Service::Request phaseCoreRequest(const PhaseService::Request& input) {
  if (input.phase != "PICK" && input.phase != "PLACE")
    throw std::invalid_argument("PICK_OR_PLACE_REQUIRED");
  if (input.seed_indices.empty() || input.seed_indices.size() > 8 ||
      input.max_branches < 1 || input.max_branches > 2)
    throw std::invalid_argument("INVALID_SEED_OR_BRANCH_BUDGET");
  std::set<uint32_t> unique;
  for (auto index : input.seed_indices)
    if (index >= 8 || !unique.insert(index).second)
      throw std::invalid_argument("INVALID_SEED_INDEX");
  if (input.phase == "PLACE" && input.pickup_departure != luggage_msgs::msg::PickupDepartureV2())
    throw std::invalid_argument("PICKUP_SUPPORT_NOT_APPLICABLE_TO_PLACE");
  Service::Request core;
  core.request_id = input.request_id;
  core.snapshot_id = input.snapshot_id;
  core.model_sha256 = input.model_sha256;
  core.scene = input.scene;
  core.pick_box_world = core.place_box_world = input.box_world;
  core.box_from_tcp = input.box_from_tcp;
  core.pick_approach_world = core.place_entry_world = input.entry_world;
  core.pick_lift_world = core.place_retreat_world = input.exit_world;
  core.box_wdh = input.box_wdh;
  core.pickup_departure = input.pickup_departure;
  core.pick_entry_seed_joints_flat = core.place_entry_seed_joints_flat = input.entry_seed_joints_flat;
  core.budget_s = input.budget_s;
  return core;
}

inline void checkPhase(moveit::core::RobotModelConstPtr model, const std::string& model_hash,
                       const PhaseService::Request& input, PhaseService::Response& output,
                       Checker::Elapsed elapsed = {}, Checker::SeedCompleted seed_completed = {}) {
  const auto started = Clock::now();
  output.request_id = input.request_id;
  output.snapshot_id = input.snapshot_id;
  output.model_sha256 = model_hash;
  output.phase = input.phase;
  try {
    if (input.request_id.empty() || input.snapshot_id.empty() ||
        input.model_sha256 != model_hash || !std::isfinite(input.budget_s) ||
        input.budget_s <= 0 || input.budget_s > 10)
      throw std::invalid_argument("INVALID_IDENTITY_OR_BUDGET");
    const auto core = phaseCoreRequest(input);
    Checker checker(model, core, std::move(elapsed), std::move(seed_completed));
    checker.runPhase(input.phase == "PLACE", input.seed_indices, input.max_branches,
                     output.branches, output.processed_seed_indices);
    output.complete = output.processed_seed_indices.size() == input.seed_indices.size();
    output.reason = output.complete ? (output.branches.empty() ? "NO_LOCAL_BRANCH" : "LOCAL_PHASE_VALID") :
        checker.expired() ? "DEADLINE" : "BRANCH_LIMIT";
    std::ostringstream diagnostic;
    diagnostic << "{\"seed_limit\":8,\"branch_limit\":" << input.max_branches
               << ",\"processed_seeds\":" << output.processed_seed_indices.size()
               << ",\"validated_branches\":" << output.branches.size()
               << ",\"translation_step_m\":0.005,\"joint_step_rad\":0.01}";
    output.diagnostics_json = diagnostic.str();
  } catch (const std::exception& error) {
    output.complete = false;
    output.branches.clear();
    output.processed_seed_indices.clear();
    output.reason = std::string("INVALID_QUERY: ") + error.what();
  }
  output.elapsed_s = std::chrono::duration<double>(Clock::now()-started).count();
}
} // namespace luggage_planning::operation_local
