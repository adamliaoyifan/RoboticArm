#include "luggage_planning/snapshot_scene_cache.hpp"
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <iostream>

using luggage_planning::SnapshotSceneCache;

namespace {
void require(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

std::vector<uint8_t> encode(const moveit_msgs::msg::PlanningScene& message) {
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().serialize_message(&message, &serialized);
  const auto& wire = serialized.get_rcl_serialized_message();
  return {wire.buffer, wire.buffer + wire.buffer_length};
}

moveit::core::RobotModelConstPtr model() {
  const std::string xml = R"(<robot name="cache_control">
    <link name="world"/><link name="moving"><collision><geometry><sphere radius="0.1"/></geometry></collision></link>
    <joint name="slide" type="prismatic"><parent link="world"/><child link="moving"/>
      <axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint>
    </robot>)";
  auto urdf = urdf::parseURDF(xml);
  auto srdf = std::make_shared<srdf::Model>();
  require(srdf->initString(*urdf, "<robot name='cache_control'/>") , "srdf parse");
  return std::make_shared<moveit::core::RobotModel>(urdf, srdf);
}

moveit_msgs::msg::CollisionObject box(const std::string& id, double x) {
  moveit_msgs::msg::CollisionObject object;
  object.id = id;
  object.header.frame_id = "world";
  object.operation = object.ADD;
  object.pose.orientation.w = 1.;
  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions = {0.2, 0.2, 0.2};
  object.primitives.push_back(primitive);
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.;
  pose.position.x = x;
  object.primitive_poses.push_back(pose);
  return object;
}

bool collision(const planning_scene::PlanningScene& scene, double position) {
  moveit::core::RobotState state(scene.getCurrentState());
  state.setVariablePosition("slide", position);
  state.update();
  collision_detection::CollisionRequest request;
  collision_detection::CollisionResult result;
  scene.checkCollision(request, result, state);
  return result.collision;
}
}  // namespace

int main() {
  try {
    auto robot = model();
    planning_scene::PlanningScene original(robot);
    original.getCurrentStateNonConst().setToDefaultValues();
    moveit_msgs::msg::PlanningScene message;
    original.getPlanningSceneMsg(message);
    message.world.collision_objects.push_back(box("obstacle", 1.));
    const auto initial = encode(message);
    SnapshotSceneCache cache(robot, "model-a");
    SnapshotSceneCache::Preparation preparation;
    const auto& cold = cache.acquire(initial, "model-a", preparation);
    require(!preparation.hit && cache.retainedScenes() == 1, "cold miss retains one native scene");
    require(!collision(*cold.scene, 0.) && collision(*cold.scene, 1.), "cold positive/negative collisions");
    const auto* address = cold.scene.get();
    const auto& warm = cache.acquire(initial, "model-a", preparation);
    require(preparation.hit && address == warm.scene.get(), "warm reuses actual native scene");
    require(preparation.decode_s == 0. && preparation.build_s == 0., "warm skips scene construction only");
    require(!collision(*warm.scene, 0.) && collision(*warm.scene, 1.), "warm collision parity");
    require(warm.scene->getCurrentState().getVariablePosition("slide") == 0., "queries do not mutate snapshot state");

    // Canonical cargo identity must survive MoveIt's world storage and the
    // full-message / diff-message round trip used by the execution owner.
    auto tagged = message;
    tagged.world.collision_objects[0].type.db = "elfin:phase-geometry:v1";
    tagged.world.collision_objects[0].type.key = "frozen-authority-version-3";
    planning_scene::PlanningScene tagged_scene(robot);
    require(tagged_scene.setPlanningSceneMsg(tagged), "tagged full scene applies");
    moveit_msgs::msg::PlanningScene roundtrip;
    tagged_scene.getPlanningSceneMsg(roundtrip);
    require(roundtrip.world.collision_objects.size() == 1, "one tagged world object retained");
    require(roundtrip.world.collision_objects[0].type == tagged.world.collision_objects[0].type,
            "native full scene retains canonical authority metadata");
    moveit_msgs::msg::PlanningScene phase_update;
    phase_update.is_diff = true;
    phase_update.robot_state.is_diff = true;
    phase_update.world.collision_objects = tagged.world.collision_objects;
    phase_update.world.collision_objects[0].type.key = "frozen-authority-version-4";
    tagged_scene.setPlanningSceneDiffMsg(phase_update);
    tagged_scene.getPlanningSceneMsg(roundtrip);
    require(roundtrip.world.collision_objects[0].type == phase_update.world.collision_objects[0].type,
            "native diff updates canonical authority version");
    require(!collision(tagged_scene, 0.) && collision(tagged_scene, 1.),
            "authority metadata does not change fixed-state collision verdicts");

    unsigned comparisons = 0;
    auto compare = [&](const moveit_msgs::msg::PlanningScene& input) {
      planning_scene::PlanningScene baseline(robot);
      require(baseline.setPlanningSceneMsg(input), "baseline full scene applies");
      const auto bytes = encode(input);
      const auto& prepared = cache.acquire(bytes, "model-a", preparation);
      require(!preparation.hit, "changed full bytes invalidate cache");
      for (double q : {-1., 0., .5, 1., 1.5}) {
        require(collision(baseline, q) == collision(*prepared.scene, q), "fixed-state collision parity");
        ++comparisons;
      }
      cache.acquire(bytes, "model-a", preparation);
      require(preparation.hit, "replacement subsequently warm");
      require(cache.retainedScenes() == 1, "native scene count bounded under churn");
    };

    auto changed = message;
    changed.world.collision_objects[0].primitive_poses[0].position.x = .5;
    compare(changed);
    changed = message;
    changed.allowed_collision_matrix.entry_names = {"moving", "obstacle"};
    moveit_msgs::msg::AllowedCollisionEntry row;
    row.enabled = {true, true};
    changed.allowed_collision_matrix.entry_values = {row, row};
    compare(changed);
    require(!collision(*cache.acquire(encode(changed), "model-a", preparation).scene, 1.), "changed ACM applied");
    changed = message;
    changed.robot_state.joint_state.position[0] = .25;
    compare(changed);
    require(cache.acquire(encode(changed), "model-a", preparation).scene->getCurrentState().getVariablePosition("slide") == .25,
            "changed snapshot robot state applied");
    changed = message;
    moveit_msgs::msg::AttachedCollisionObject attached;
    attached.link_name = "moving";
    attached.object = box("payload", .5);
    attached.object.header.frame_id = "moving";
    attached.touch_links = {"moving"};
    changed.robot_state.attached_collision_objects.push_back(attached);
    compare(changed);
    require(cache.acquire(encode(changed), "model-a", preparation).scene->getCurrentState().hasAttachedBody("payload"),
            "changed attachment applied");
    changed = message;
    geometry_msgs::msg::TransformStamped transform;
    // MoveIt's fixed-frame message maps header source into child target.
    transform.header.frame_id = "fixture";
    transform.child_frame_id = "world";
    transform.transform.rotation.w = 1.;
    transform.transform.translation.x = -1.;
    changed.fixed_frame_transforms.push_back(transform);
    changed.world.collision_objects[0].header.frame_id = "fixture";
    compare(changed);
    require(collision(*cache.acquire(encode(changed), "model-a", preparation).scene, 0.), "changed frame transform applied");
    changed = message;
    moveit_msgs::msg::LinkPadding padding;
    padding.link_name = "moving";
    padding.padding = .5;
    changed.link_padding.push_back(padding);
    compare(changed);

    bool rejected = false;
    try { cache.acquire(initial, "another-model", preparation); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "different model identity rejected");
    changed = message;
    changed.is_diff = true;
    rejected = false;
    try { cache.acquire(encode(changed), "model-a", preparation); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected && cache.retainedScenes() == 0, "invalid replacement is not cached");
    cache.acquire(initial, "model-a", preparation);
    require(!preparation.hit, "failed replacement evicted old scene");
    for (unsigned i = 0; i < 100; ++i) {
      changed = message;
      changed.world.collision_objects[0].primitive_poses[0].position.x = .01 * i;
      compare(changed);
    }
    std::cout << "PASS cold/warm, world/ACM/state/attachment/TF/padding invalidation, model identity, "
              << "query isolation, invalid replacement, 100-scene eviction; fixed-state parity "
              << comparisons << '/' << comparisons << '\n';
  } catch (const std::exception& error) {
    std::cerr << "FAIL " << error.what() << '\n';
    return 1;
  }
}
