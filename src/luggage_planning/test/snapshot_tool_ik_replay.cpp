// Offline native controls/replay. Does not create services or move a robot.
// The manifest contains '<raw CDR sha256> <archived request.cdr.gz>' per line.
#include "luggage_planning/snapshot_tool_ik.hpp"
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <zlib.h>
#include <fstream>
#include <future>
#include <iostream>
#include <unistd.h>

namespace {
std::string sha(const uint8_t* data, size_t size) {
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(data, size, digest);
  std::string result;
  for (auto byte : digest) {
    result += "0123456789abcdef"[byte >> 4];
    result += "0123456789abcdef"[byte & 15];
  }
  return result;
}
void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
void setScene(luggage_planning::SnapshotIKService::Request& request,
              const moveit_msgs::msg::PlanningScene& scene) {
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().serialize_message(&scene, &serialized);
  const auto& wire = serialized.get_rcl_serialized_message();
  request.scene_cdr.assign(wire.buffer, wire.buffer + wire.buffer_length);
  request.scene_sha256 = sha(request.scene_cdr.data(), request.scene_cdr.size());
}
void controls(moveit::core::RobotModelConstPtr model, const std::string& hash) {
  luggage_planning::SnapshotToolIK service(model, hash);
  planning_scene::PlanningScene source(model);
  auto& state = source.getCurrentStateNonConst();
  state.setToDefaultValues();
  state.update();
  const auto* group = model->getJointModelGroup("elfin_arm");
  const auto* tcp = model->getLinkModel("suction_contact_frame");
  auto& acm = source.getAllowedCollisionMatrixNonConst();
  for (const auto& link : model->getLinkModelNames())
    acm.setEntry(link, model->getLinkModelNames(), true);
  moveit_msgs::msg::PlanningScene scene;
  source.getPlanningSceneMsg(scene);
  luggage_planning::SnapshotIKService::Request request;
  request.request_id = "positive-cold";
  request.snapshot_id = "fixture";
  request.model_sha256 = hash;
  request.budget_s = 10.;
  auto setTarget = [&]() {
    std::vector<double> joints;
    state.copyJointGroupPositions(group, joints);
    std::copy(joints.begin(), joints.end(), request.seed_joints.begin());
    const auto pose = state.getGlobalLinkTransform(tcp);
    request.world_from_tool.position.x = pose.translation().x();
    request.world_from_tool.position.y = pose.translation().y();
    request.world_from_tool.position.z = pose.translation().z();
    const Eigen::Quaterniond q(pose.linear());
    request.world_from_tool.orientation.x = q.x();
    request.world_from_tool.orientation.y = q.y();
    request.world_from_tool.orientation.z = q.z();
    request.world_from_tool.orientation.w = q.w();
  };
  setTarget();
  setScene(request, scene);
  auto run = [&](const auto& input, bool success) {
    luggage_planning::SnapshotIKService::Response response;
    service.handle(input, response);
    std::cout << "{\"control\":" << std::quoted(input.request_id)
              << ",\"success\":" << (response.success ? "true" : "false")
              << ",\"complete\":" << (response.complete ? "true" : "false")
              << ",\"checked_states\":" << response.checked_states
              << ",\"reason\":" << std::quoted(response.reason)
              << ",\"diagnostics\":" << response.diagnostics_json << "}\n";
    require(response.success == success, "unexpected native service control verdict");
    if (success) require(response.checked_states >= 2, "success must repeat final collision validation");
    return response;
  };
  run(request, true);
  request.request_id = "positive-warm";
  run(request, true);
  state.setVariablePosition("elfin_joint1", .1);
  state.update();
  setTarget();
  request.request_id = "different-seed-target-same-scene";
  run(request, true);
  auto invalid = request;
  invalid.request_id = "warm-limits-negative";
  invalid.seed_joints[0] = 100.;
  run(invalid, false);
  invalid = request;
  invalid.request_id = "warm-model-negative";
  invalid.model_sha256 = "wrong-model";
  run(invalid, false);
  invalid = request;
  invalid.request_id = "warm-scene-sha-negative";
  invalid.scene_sha256 = "wrong-scene";
  run(invalid, false);
  moveit_msgs::msg::CollisionObject obstacle;
  obstacle.id = "target-blocker";
  obstacle.header.frame_id = "world";
  obstacle.pose = request.world_from_tool;
  obstacle.operation = obstacle.ADD;
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape.BOX;
  shape.dimensions = {.5, .5, .5};
  obstacle.primitives.push_back(shape);
  geometry_msgs::msg::Pose identity;
  identity.orientation.w = 1.;
  obstacle.primitive_poses.push_back(identity);
  scene.world.collision_objects.push_back(obstacle);
  setScene(request, scene);
  request.request_id = "collision-negative-cold";
  run(request, false);
  request.request_id = "collision-negative-warm";
  run(request, false);
  scene.world.collision_objects.clear();
  setScene(request, scene);
  request.request_id = "evicted-scene-positive";
  run(request, true);
  // Concurrent callers use one instance: no overlapping scene/solver mutation.
  std::vector<std::future<luggage_planning::SnapshotIKService::Response>> futures;
  for (unsigned i = 0; i < 8; ++i) {
    auto input = request;
    input.request_id = "concurrent-" + std::to_string(i);
    futures.push_back(std::async(std::launch::async, [&, input]() {
      luggage_planning::SnapshotIKService::Response result;
      service.handle(input, result);
      return result;
    }));
  }
  for (auto& future : futures) {
    const auto result = future.get();
    require(result.success && result.checked_states >= 2, "concurrent request isolation");
  }
  std::cout << "{\"control\":\"eight-concurrent-independent-queries\",\"success\":true}\n";
}

std::vector<uint8_t> readRequest(const std::string& path) {
  gzFile file = gzopen(path.c_str(), "rb");
  if (!file) throw std::runtime_error("cannot open " + path);
  std::vector<uint8_t> bytes;
  std::array<uint8_t, 65536> block;
  int count;
  while ((count = gzread(file, block.data(), block.size())) > 0) {
    bytes.insert(bytes.end(), block.begin(), block.begin() + count);
    if (bytes.size() > 65 * 1024 * 1024) { gzclose(file); throw std::runtime_error("request size limit"); }
  }
  const int closed = gzclose(file);
  require(count == 0 && closed == Z_OK, "invalid compressed request");
  return bytes;
}
size_t residentBytes() {
  std::ifstream memory("/proc/self/statm");
  size_t total = 0, resident = 0;
  memory >> total >> resident;
  return resident * static_cast<size_t>(sysconf(_SC_PAGESIZE));
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
    require(arguments.size() == 2, "usage: replay --controls|manifest.txt [--ros-args --params-file model.yaml]");
    auto node = std::make_shared<rclcpp::Node>("snapshot_cache_replay",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto model = loader.getModel();
    require(static_cast<bool>(model), "missing model");
    std::string xml, semantic;
    node->get_parameter("robot_description", xml);
    node->get_parameter("robot_description_semantic", semantic);
    const auto identity = xml + semantic;
    const auto hash = sha(reinterpret_cast<const uint8_t*>(identity.data()), identity.size());
    if (arguments[1] == "--controls") {
      controls(model, hash);
    } else {
      luggage_planning::SnapshotToolIK service(model, hash);
      std::ifstream manifest(arguments[1]);
      require(manifest.good(), "missing replay manifest");
      std::string expected, path;
      size_t index = 0;
      while (manifest >> expected >> path) {
        const auto bytes = readRequest(path);
        require(sha(bytes.data(), bytes.size()) == expected, "raw request identity mismatch");
        rclcpp::SerializedMessage serialized(bytes.size());
        auto& wire = serialized.get_rcl_serialized_message();
        std::memcpy(wire.buffer, bytes.data(), bytes.size());
        wire.buffer_length = bytes.size();
        luggage_planning::SnapshotIKService::Request request;
        rclcpp::Serialization<luggage_planning::SnapshotIKService::Request>().deserialize_message(&serialized, &request);
        require(request.model_sha256 == hash, "archived model identity mismatch");
        luggage_planning::SnapshotIKService::Response response;
        service.handle(request, response);
        std::cout << std::setprecision(12) << "{\"index\":" << index++
                  << ",\"request_id\":" << std::quoted(request.request_id)
                  << ",\"scene_sha256\":" << std::quoted(response.scene_sha256)
                  << ",\"success\":" << (response.success ? "true" : "false")
                  << ",\"complete\":" << (response.complete ? "true" : "false")
                  << ",\"reason\":" << std::quoted(response.reason)
                  << ",\"checked_states\":" << response.checked_states
                  << ",\"elapsed_s\":" << response.elapsed_s
                  << ",\"rss_bytes\":" << residentBytes() << ",\"joints\":[";
        for (size_t i = 0; i < response.joints.size(); ++i) {
          if (i) std::cout << ',';
          std::cout << response.joints[i];
        }
        std::cout << "],\"diagnostics\":" << response.diagnostics_json << "}\n";
        if (index % 100 == 0) std::cout.flush();
      }
    }
    rclcpp::shutdown();
  } catch (const std::exception& error) {
    std::cerr << "FAIL " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
