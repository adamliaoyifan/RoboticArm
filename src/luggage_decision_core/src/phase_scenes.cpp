#include "luggage_decision_core/phase_scenes.hpp"
#include <shape_msgs/msg/solid_primitive.hpp>
#include <algorithm>

namespace luggage_decision_core {
geometry_msgs::msg::Pose pose_message(const Pose& pose) {
  geometry_msgs::msg::Pose result;result.position.x=pose.translation().x();
  result.position.y=pose.translation().y();result.position.z=pose.translation().z();
  Eigen::Quaterniond q(pose.linear());result.orientation.x=q.x();result.orientation.y=q.y();
  result.orientation.z=q.z();result.orientation.w=q.w();return result;
}
namespace {
moveit_msgs::msg::CollisionObject object(const std::string& id,const Vector3& dimensions,
                                        const Pose& pose,const std::string& frame) {
  moveit_msgs::msg::CollisionObject result;result.id=id;result.header.frame_id=frame;
  result.operation=moveit_msgs::msg::CollisionObject::ADD;result.pose.orientation.w=1.;
  shape_msgs::msg::SolidPrimitive primitive;primitive.type=shape_msgs::msg::SolidPrimitive::BOX;
  primitive.dimensions={dimensions.x(),dimensions.y(),dimensions.z()};
  result.primitives={primitive};result.primitive_poses={pose_message(pose)};return result;
}

std::unique_ptr<SceneOwner> world_phase(const SceneOwner& base,const Box& box,const Contact& contact,
                                       const Pose& nominal,const char* suffix,double margin) {
  const auto& id=box.pickup_object_id.empty()?box.id:box.pickup_object_id;
  const auto payload=object(id,contact.collision_dimensions_wdh,
      nominal*contact.box_from_tool*contact.tool_from_collision_box,"world");
  return base.payload_phase(payload,std::nullopt,box.id+suffix,margin);
}
}
PickupScenes build_pickup_scenes(const SceneOwner& base,const Box& box,const Contact& contact,double margin) {
  if (base.has_attached_bodies()) throw std::invalid_argument("UNLOADED_REQUEST_REQUIRED");
  if (!contact.collision_dimensions_wdh.allFinite() || (contact.collision_dimensions_wdh.array()<=0.).any())
    throw std::invalid_argument("FROZEN_COLLISION_ENVELOPE_REQUIRED");
  require_pose(contact.tool_from_collision_box);
  const auto& id=box.pickup_object_id.empty()?box.id:box.pickup_object_id;
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name="suction_contact_frame";
  attached.touch_links={"suction_panel","suction_contact_frame"};
  attached.object=object(id,contact.collision_dimensions_wdh,contact.tool_from_collision_box,attached.link_name);
  return {world_phase(base,box,contact,box.world_from_pick_box,":0",margin),
          base.payload_phase(attached.object,attached,box.id+":1",margin)};
}
std::unique_ptr<SceneOwner> build_placed_scene(const SceneOwner& base,const Box& box,const Binding& binding,
                                               const Pose& world_from_container,double margin) {
  return world_phase(base,box,binding.contact,world_from_container*binding.placement.container_from_box,":2",margin);
}
PhaseScenes build_phase_scenes(const SceneOwner& base,const Box& box,const Binding& binding,
                              const Pose& world_from_container,double planning_margin_m) {
  auto phases=build_pickup_scenes(base,box,binding.contact,planning_margin_m);
  return {{std::move(phases.pickup),std::move(phases.loaded),
           build_placed_scene(base,box,binding,world_from_container,planning_margin_m)}};
}
std::array<moveit_msgs::msg::PlanningScene,3> PhaseScenes::materialize_messages() const {
  return {owners[0]->message(),owners[1]->message(),owners[2]->message()};
}
}  // namespace luggage_decision_core
