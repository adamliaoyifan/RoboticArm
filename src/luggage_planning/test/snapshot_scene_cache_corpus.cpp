// Collision parity at every archived request seed; no IK search or robot I/O.
#include "luggage_msgs/srv/refine_snapshot_tool_target_v2.hpp"
#include "luggage_planning/snapshot_scene_cache.hpp"
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <openssl/sha.h>
#include <rclcpp/rclcpp.hpp>
#include <zlib.h>
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>

namespace {
std::string sha(const uint8_t* data, size_t size) {
  unsigned char bytes[SHA256_DIGEST_LENGTH];
  SHA256(data, size, bytes);
  std::string result;
  for (auto byte : bytes) {
    result += "0123456789abcdef"[byte >> 4];
    result += "0123456789abcdef"[byte & 15];
  }
  return result;
}
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
std::vector<uint8_t> read(const std::string& path) {
  gzFile file = gzopen(path.c_str(), "rb");
  require(file != nullptr, "missing request file");
  std::vector<uint8_t> result;
  std::array<uint8_t, 65536> buffer;
  int count;
  while ((count = gzread(file, buffer.data(), buffer.size())) > 0) {
    result.insert(result.end(), buffer.begin(), buffer.begin() + count);
    if (result.size() > 65 * 1024 * 1024) { gzclose(file); throw std::runtime_error("oversize request"); }
  }
  const int closed = gzclose(file);
  require(count == 0 && closed == Z_OK, "invalid gzip request");
  return result;
}
template <typename Message>
Message decode(const std::vector<uint8_t>& bytes) {
  rclcpp::SerializedMessage serialized(bytes.size());
  auto& wire = serialized.get_rcl_serialized_message();
  std::memcpy(wire.buffer, bytes.data(), bytes.size());
  wire.buffer_length = bytes.size();
  Message result;
  rclcpp::Serialization<Message>().deserialize_message(&serialized, &result);
  return result;
}
bool collision(const planning_scene::PlanningScene& scene,
               const moveit::core::JointModelGroup* group, const std::array<double, 6>& joints) {
  moveit::core::RobotState state(scene.getCurrentState());
  state.setJointGroupPositions(group, joints.data());
  state.update();
  collision_detection::CollisionRequest query;
  collision_detection::CollisionResult result;
  scene.checkCollision(query, result, state);
  return result.collision;
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
    require(arguments.size() == 2, "usage: parity requests.txt --ros-args --params-file model.yaml");
    auto node = std::make_shared<rclcpp::Node>("snapshot_scene_cache_corpus",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    robot_model_loader::RobotModelLoader loader(node, "robot_description", false);
    const auto model = loader.getModel();
    require(static_cast<bool>(model), "model unavailable");
    std::string xml, semantic;
    node->get_parameter("robot_description", xml);
    node->get_parameter("robot_description_semantic", semantic);
    const auto identity = xml + semantic;
    const auto model_hash = sha(reinterpret_cast<const uint8_t*>(identity.data()), identity.size());
    const auto* group = model->getJointModelGroup("elfin_arm");
    require(group && group->getVariableCount() == 6, "canonical joint group unavailable");
    luggage_planning::SnapshotSceneCache cache(model, model_hash);
    std::ifstream manifest(arguments[1]);
    require(manifest.good(), "manifest unavailable");
    std::string expected, path;
    size_t index = 0, mismatches = 0, collision_count = 0, hits = 0;
    while (manifest >> expected >> path) {
      const auto bytes = read(path);
      require(sha(bytes.data(), bytes.size()) == expected, "raw request identity mismatch");
      const auto request = decode<luggage_msgs::srv::RefineSnapshotToolTargetV2::Request>(bytes);
      require(request.model_sha256 == model_hash, "model identity mismatch");
      require(request.scene_sha256 == sha(request.scene_cdr.data(), request.scene_cdr.size()), "scene identity mismatch");
      // Baseline independently decodes the caller's bytes; it does not borrow
      // the cached message, state, collision world or any cached verdict.
      const auto message = decode<moveit_msgs::msg::PlanningScene>(request.scene_cdr);
      require(!message.is_diff && !message.robot_state.is_diff, "full scene required");
      planning_scene::PlanningScene baseline(model);
      require(baseline.setPlanningSceneMsg(message), "baseline scene apply failed");
      luggage_planning::SnapshotSceneCache::Preparation preparation;
      const auto& cached = cache.acquire(request.scene_cdr, model_hash, preparation);
      const bool old_result = collision(baseline, group, request.seed_joints);
      const bool new_result = collision(*cached.scene, group, request.seed_joints);
      collision_count += old_result;
      mismatches += old_result != new_result;
      hits += preparation.hit;
      std::cout << "{\"index\":" << index++ << ",\"request_id\":" << std::quoted(request.request_id)
                << ",\"request_sha256\":" << std::quoted(expected)
                << ",\"scene_sha256\":" << std::quoted(request.scene_sha256)
                << ",\"cache_hit\":" << (preparation.hit ? "true" : "false")
                << ",\"fresh_collision\":" << (old_result ? "true" : "false")
                << ",\"cached_collision\":" << (new_result ? "true" : "false") << "}\n";
      if (index % 100 == 0) std::cout.flush();
    }
    std::cerr << "PARITY total=" << index << " mismatches=" << mismatches
              << " colliding=" << collision_count << " clear=" << index - collision_count
              << " cache_hits=" << hits << '\n';
    // Report both counts even if this corpus contains only one outcome. The
    // separate native fixtures explicitly exercise clear and colliding states.
    require(index > 0 && mismatches == 0, "fixed-state collision parity failed");
    rclcpp::shutdown();
  } catch (const std::exception& error) {
    std::cerr << "FAIL " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
