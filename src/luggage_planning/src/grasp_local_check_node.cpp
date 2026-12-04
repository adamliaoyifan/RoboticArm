// Both read-only local services use one collision/IK implementation.
#include "luggage_planning/operation_local_phase.hpp"
#include "luggage_planning/snapshot_tool_ik.hpp"
using namespace luggage_planning::operation_local;
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "grasp_local_check",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(
          true));
  robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
  auto model = loader.getModel();
  if (!model)
    throw std::runtime_error("model unavailable");
  std::string xml, semantic;
  node->get_parameter("robot_description", xml);
  node->get_parameter("robot_description_semantic", semantic);
  auto hash = sha(xml + semantic);
  luggage_planning::SnapshotToolIK snapshot_ik(model, hash);
  auto ik_service = node->create_service<luggage_planning::SnapshotIKService>(
      "/joint_operation/refine_snapshot_tool_target",
      [&](luggage_planning::SnapshotIKService::Request::SharedPtr req,
          luggage_planning::SnapshotIKService::Response::SharedPtr res) {
        snapshot_ik.handle(*req, *res);
      });
  auto service = node->create_service<Service>(
      "/placement_prior/check_local_paths",
      [&](Service::Request::SharedPtr req, Service::Response::SharedPtr res) {
        const auto start = Clock::now();
        res->request_id = req->request_id;
        res->snapshot_id = req->snapshot_id;
        res->model_sha256 = hash;
        try {
          if (req->request_id.empty() || req->snapshot_id.empty() ||
              req->model_sha256 != hash || !std::isfinite(req->budget_s) ||
              req->budget_s <= 0 || req->budget_s > 10)
            throw std::invalid_argument("invalid identity or budget");
          Checker(model, *req).run(*res);
        } catch (const std::exception &e) {
          res->complete = false;
          res->reason = std::string("INVALID_QUERY: ") + e.what();
          res->pick_branches.clear();
          res->place_branches.clear();
        }
        res->elapsed_s =
            std::chrono::duration<double>(Clock::now() - start).count();
      });
  auto phase_service = node->create_service<PhaseService>(
      "/joint_operation/check_local_phase",
      [&](PhaseService::Request::SharedPtr request, PhaseService::Response::SharedPtr response) {
        checkPhase(model, hash, *request, *response);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
