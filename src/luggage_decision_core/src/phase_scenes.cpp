#include "luggage_decision_core/phase_scenes.hpp"
#include <shape_msgs/msg/solid_primitive.hpp>
#include <algorithm>

namespace luggage_decision_core {
namespace {
geometry_msgs::msg::Pose pose_message(const Pose& pose) {
  geometry_msgs::msg::Pose result;result.position.x=pose.translation().x();
  result.position.y=pose.translation().y();result.position.z=pose.translation().z();
  Eigen::Quaterniond q(pose.linear());result.orientation.x=q.x();result.orientation.y=q.y();
  result.orientation.z=q.z();result.orientation.w=q.w();return result;
}
moveit_msgs::msg::CollisionObject object(const std::string& id,const Vector3& dimensions,
                                        const Pose& pose,const std::string& frame) {
  moveit_msgs::msg::CollisionObject result;result.id=id;result.header.frame_id=frame;
  result.operation=moveit_msgs::msg::CollisionObject::ADD;result.pose.orientation.w=1.;
  shape_msgs::msg::SolidPrimitive primitive;primitive.type=shape_msgs::msg::SolidPrimitive::BOX;
  primitive.dimensions={dimensions.x(),dimensions.y(),dimensions.z()};
  result.primitives={primitive};result.primitive_poses={pose_message(pose)};return result;
}

}
PhaseScenes build_phase_scenes(const SceneOwner& base,const Box& box,const Binding& binding,
                              const Pose& world_from_container,double planning_margin_m) {
  const std::string payload_id=box.pickup_object_id.empty()?box.id:box.pickup_object_id;
  if (base.has_attached_bodies()) throw std::invalid_argument("UNLOADED_REQUEST_REQUIRED");
  const auto& contact=binding.contact;
  if (!contact.collision_dimensions_wdh.allFinite() || (contact.collision_dimensions_wdh.array()<=0.).any())
    throw std::invalid_argument("FROZEN_COLLISION_ENVELOPE_REQUIRED");
  require_pose(contact.tool_from_collision_box);
  PhaseScenes result;
  for (std::size_t phase=0;phase<3;++phase) {
    moveit_msgs::msg::CollisionObject payload;
    std::optional<moveit_msgs::msg::AttachedCollisionObject> attachment;
    if (phase==1) {
      moveit_msgs::msg::AttachedCollisionObject attached;attached.link_name="suction_contact_frame";
      attached.touch_links={"suction_panel","suction_contact_frame"};
      attached.object=object(payload_id,contact.collision_dimensions_wdh,contact.tool_from_collision_box,attached.link_name);
      payload=attached.object;attachment=std::move(attached);
    } else {
      const Pose nominal=phase==0?box.world_from_pick_box:world_from_container*binding.placement.container_from_box;
      payload=object(payload_id,contact.collision_dimensions_wdh,
          nominal*contact.box_from_tool*contact.tool_from_collision_box,"world");
    }
    result.owners[phase]=base.payload_phase(payload,attachment,box.id+":"+std::to_string(phase),
                                            planning_margin_m);
  }
  return result;
}
std::array<moveit_msgs::msg::PlanningScene,3> PhaseScenes::materialize_messages() const {
  return {owners[0]->message(),owners[1]->message(),owners[2]->message()};
}
}  // namespace luggage_decision_core
