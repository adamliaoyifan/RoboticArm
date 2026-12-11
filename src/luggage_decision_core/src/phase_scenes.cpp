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
void reset_payload_contacts(moveit_msgs::msg::AllowedCollisionMatrix& acm,const std::string& id) {
  for (const auto& name : {id,std::string("suction_panel"),std::string("suction_contact_frame")}) {
    if (std::find(acm.entry_names.begin(),acm.entry_names.end(),name)!=acm.entry_names.end()) continue;
    acm.entry_names.push_back(name);
    for (auto& row : acm.entry_values) row.enabled.push_back(false);
    moveit_msgs::msg::AllowedCollisionEntry row;row.enabled.resize(acm.entry_names.size(),false);
    acm.entry_values.push_back(row);
  }
  const auto index=std::distance(acm.entry_names.begin(),std::find(acm.entry_names.begin(),acm.entry_names.end(),id));
  for (std::size_t i=0;i<acm.entry_names.size();++i) {
    const bool allowed=acm.entry_names[i]=="suction_panel" || acm.entry_names[i]=="suction_contact_frame";
    acm.entry_values[i].enabled[index]=allowed;acm.entry_values[index].enabled[i]=allowed;
  }
  auto found=std::find(acm.default_entry_names.begin(),acm.default_entry_names.end(),id);
  if (found==acm.default_entry_names.end()) {acm.default_entry_names.push_back(id);acm.default_entry_values.push_back(false);}
  else acm.default_entry_values[std::distance(acm.default_entry_names.begin(),found)]=false;
}
}
PhaseScenes build_phase_scenes(const SceneOwner& base,const Box& box,const Binding& binding,
                              const Pose& world_from_container) {
  auto message=base.message();
  const std::string payload_id=box.pickup_object_id.empty()?box.id:box.pickup_object_id;
  if (!message.robot_state.attached_collision_objects.empty()) throw std::invalid_argument("UNLOADED_REQUEST_REQUIRED");
  const auto& contact=binding.contact;
  if (!contact.collision_dimensions_wdh.allFinite() || (contact.collision_dimensions_wdh.array()<=0.).any())
    throw std::invalid_argument("FROZEN_COLLISION_ENVELOPE_REQUIRED");
  require_pose(contact.tool_from_collision_box);
  auto& world=message.world.collision_objects;
  world.erase(std::remove_if(world.begin(),world.end(),[&](const auto& value){return value.id==payload_id;}),world.end());
  reset_payload_contacts(message.allowed_collision_matrix,payload_id);
  PhaseScenes result;
  for (std::size_t phase=0;phase<3;++phase) {
    auto current=message;
    if (phase==1) {
      moveit_msgs::msg::AttachedCollisionObject attached;attached.link_name="suction_contact_frame";
      attached.touch_links={"suction_panel","suction_contact_frame"};
      attached.object=object(payload_id,contact.collision_dimensions_wdh,contact.tool_from_collision_box,attached.link_name);
      current.robot_state.attached_collision_objects={attached};
    } else {
      const Pose nominal=phase==0?box.world_from_pick_box:world_from_container*binding.placement.container_from_box;
      current.world.collision_objects.push_back(object(payload_id,contact.collision_dimensions_wdh,
          nominal*contact.box_from_tool*contact.tool_from_collision_box,"world"));
    }
    result.messages[phase]=current;
    result.owners[phase]=base.phase(current,base.identity()+":"+box.id+":"+std::to_string(phase));
  }
  return result;
}
}  // namespace luggage_decision_core
