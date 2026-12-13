// One private full scene, tied to one immutable loaded RobotModel.
#pragma once
#include <luggage_planning/tool_arm_acm_policy.hpp>

#include <moveit/planning_scene/planning_scene.h>
#include <rclcpp/serialization.hpp>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace luggage_planning {

// The owner must serialize acquire AND the complete query, including collision
// and IK callbacks. Const MoveIt APIs do not promise independent backend/plugin
// scratch storage. Never expose this entry beyond that critical section.
class SnapshotSceneCache {
 public:
  struct Preparation {
    bool hit = false;
    const char* stage = "scene_decode";
    double lookup_s = 0.;
    double decode_s = 0.;
    double build_s = 0.;
  };
  struct Entry {
    std::vector<uint8_t> cdr;
    moveit_msgs::msg::PlanningScene message;
    std::unique_ptr<planning_scene::PlanningScene> scene;
  };

  SnapshotSceneCache(moveit::core::RobotModelConstPtr model, std::string model_hash)
      : model_(std::move(model)), model_hash_(std::move(model_hash)) {}

  const Entry& acquire(const std::vector<uint8_t>& cdr, const std::string& model_hash,
                       Preparation& preparation) {
    preparation = {};
    const auto lookup_began = std::chrono::steady_clock::now();
    if (model_hash != model_hash_ || cdr.empty() || cdr.size() > 64 * 1024 * 1024)
      throw std::invalid_argument("identity or scene bytes mismatch");
    // Exact bytes cover world, attachment, ACM, transforms, padding/scaling and
    // snapshot robot state. Hashes/labels alone never establish a cache hit.
    if (entry_ && entry_->cdr == cdr) {
      preparation.hit = true;
      preparation.lookup_s = secondsSince(lookup_began);
      return *entry_;
    }

    // Evict BEFORE construction: at most one decoded message and one native
    // PlanningScene (including collision world/broadphase) belong to this cache,
    // even during replacement. No retired scene survives in an LRU/shared_ptr.
    // This bounds retained native scene count, not an exact allocator byte total;
    // the frozen-corpus resource check measures RSS including backend allocations.
    entry_.reset();
    preparation.lookup_s = secondsSince(lookup_began);
    auto candidate = std::make_unique<Entry>();
    auto began = std::chrono::steady_clock::now();
    rclcpp::SerializedMessage serialized(cdr.size());
    auto& wire = serialized.get_rcl_serialized_message();
    std::memcpy(wire.buffer, cdr.data(), cdr.size());
    wire.buffer_length = cdr.size();
    rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().deserialize_message(
        &serialized, &candidate->message);
    const auto& message = candidate->message;
    if (message.is_diff || message.robot_state.is_diff || message.robot_model_name != model_->getName())
      throw std::invalid_argument("full model-matched scene required");
    preparation.decode_s = secondsSince(began);
    preparation.stage = "scene_build";
    began = std::chrono::steady_clock::now();
    candidate->scene = std::make_unique<planning_scene::PlanningScene>(model_);
    if (!candidate->scene->setPlanningSceneMsg(message))
      throw std::invalid_argument("invalid full scene");
    requireToolArmSelfCollisionChecked(*candidate->scene);
    candidate->cdr = cdr;
    preparation.build_s = secondsSince(began);
    entry_ = std::move(candidate);
    return *entry_;
  }

  size_t retainedScenes() const { return entry_ ? 1 : 0; }
  size_t retainedWireBytes() const { return entry_ ? entry_->cdr.size() : 0; }

 private:
  static double secondsSince(std::chrono::steady_clock::time_point began) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  }
  const moveit::core::RobotModelConstPtr model_;
  const std::string model_hash_;
  std::unique_ptr<Entry> entry_;
};
}  // namespace luggage_planning
