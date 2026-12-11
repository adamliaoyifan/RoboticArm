#include "luggage_decision_core/scene_owner.hpp"
#include <luggage_planning/tool_arm_acm_policy.hpp>
#include <luggage_planning/collision_policy.hpp>
#include <rclcpp/serialization.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <cstring>
#include <set>
#include <map>

namespace luggage_decision_core {
SceneOwner::SceneOwner(const std::string& xml, const std::string& semantic)
    : model_sha_(sha256(xml+semantic)) {
  auto urdf=urdf::parseURDF(xml);
  auto srdf=std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initString(*urdf,semantic)) throw std::invalid_argument("MODEL_INVALID");
  model_=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  group_=model_->getJointModelGroup("elfin_arm");
  tool_=model_->getLinkModel("suction_contact_frame");
  if (!group_ || group_->getVariableCount()!=6 || !tool_ || model_->getModelFrame()!="world")
    throw std::invalid_argument("MODEL_FRAME_GROUP_TOOL_INVALID");
  tool_arm_pairs_=collision_detection::AllowedCollisionMatrix(model_->getLinkModelNamesWithCollisionGeometry(),true);
  for (const auto* tool : luggage_planning::kToolCollisionLinks)
    for (const auto* arm : luggage_planning::kMovingArmCollisionLinks) {
      if (!model_->hasLinkModel(tool) || !model_->hasLinkModel(arm))
        throw std::invalid_argument("ALL_24_TOOL_ARM_PAIRS_REQUIRED");
      tool_arm_pairs_.setEntry(tool,arm,false);
    }
}
bool SceneOwner::acquire(const std::string& raw, const std::string& expected_sha,
                         const std::string& model_sha, const std::string& observation) {
  if (raw.empty() || raw.size()>64*1024*1024 || sha256(raw)!=expected_sha ||
      model_sha!=model_sha_ || observation.empty())
    throw std::invalid_argument("SCENE_IDENTITY_MISMATCH");
  if (scene_ && raw==raw_ && observation==observation_identity_) return true;
  moveit_msgs::msg::PlanningScene message;
  rclcpp::SerializedMessage wire(raw.size());
  auto& data=wire.get_rcl_serialized_message();
  std::memcpy(data.buffer,raw.data(),raw.size());data.buffer_length=raw.size();
  rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().deserialize_message(&wire,&message);
  if (message.is_diff || message.robot_state.is_diff || message.robot_model_name!=model_->getName())
    throw std::invalid_argument("FULL_MODEL_MATCHED_SCENE_REQUIRED");
  const auto& acm=message.allowed_collision_matrix;
  if(std::set<std::string>(acm.entry_names.begin(),acm.entry_names.end()).size()!=acm.entry_names.size() ||
     std::set<std::string>(acm.default_entry_names.begin(),acm.default_entry_names.end()).size()!=acm.default_entry_names.size())
    throw std::invalid_argument("DUPLICATE_ACM_NAME");
  std::set<std::string> objects;
  for(const auto& object : message.world.collision_objects)
    if(object.id.empty() || !objects.insert(object.id).second || object.operation!=moveit_msgs::msg::CollisionObject::ADD)
      throw std::invalid_argument("FULL_SCENE_OBJECT_ID_OR_OPERATION");
  for(const auto& attached : message.robot_state.attached_collision_objects)
    if(attached.object.id.empty() || !objects.insert(attached.object.id).second)
      throw std::invalid_argument("DUPLICATE_WORLD_ATTACHMENT_ID");
  if (acm.entry_values.size()!=acm.entry_names.size() || acm.default_entry_names.size()!=acm.default_entry_values.size())
    throw std::invalid_argument("MALFORMED_ACM");
  for (const auto& row : acm.entry_values)
    if (row.enabled.size()!=acm.entry_names.size()) throw std::invalid_argument("MALFORMED_ACM");
  std::set<std::string> protected_links;
  for (auto name : luggage_planning::kToolCollisionLinks) protected_links.insert(name);
  for (auto name : luggage_planning::kMovingArmCollisionLinks) protected_links.insert(name);
  for (std::size_t i=0;i<acm.default_entry_names.size();++i)
    if (acm.default_entry_values[i] && protected_links.count(acm.default_entry_names[i]))
      throw std::invalid_argument("TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:default");
  for (std::size_t i=0;i<acm.entry_names.size();++i)
    for (std::size_t j=0;j<i;++j)
      if (acm.entry_values[i].enabled[j]!=acm.entry_values[j].enabled[i])
        throw std::invalid_argument("ASYMMETRIC_ACM");
  planning_scene::PlanningScenePtr candidate;
  bool incremental=false;
  if(scene_) {
    auto old_static=message_,new_static=message;
    for(auto* value : {&old_static,&new_static}) {
      value->world.collision_objects.clear();value->robot_state=moveit_msgs::msg::RobotState();
      value->allowed_collision_matrix=moveit_msgs::msg::AllowedCollisionMatrix();value->name.clear();
    }
    incremental=old_static==new_static;
  }
  if(incremental) {
    // Static shape ownership is shared; changed world objects are replaced.
    // Every changed input still creates a new identity and query generation.
    candidate=scene_->diff();
    moveit_msgs::msg::PlanningScene delta;delta.is_diff=true;delta.robot_state.is_diff=true;
    std::map<std::string,const moveit_msgs::msg::CollisionObject*> old_objects,new_objects;
    for(const auto& object : message_.world.collision_objects)old_objects.emplace(object.id,&object);
    for(const auto& object : message.world.collision_objects)new_objects.emplace(object.id,&object);
    for(const auto& item : old_objects) if(!new_objects.count(item.first)) {
      moveit_msgs::msg::CollisionObject removed;removed.id=item.first;removed.operation=moveit_msgs::msg::CollisionObject::REMOVE;
      delta.world.collision_objects.push_back(removed);
    }
    for(const auto& item : new_objects) {
      const auto old=old_objects.find(item.first);
      if(old==old_objects.end() || !(*old->second==*item.second))delta.world.collision_objects.push_back(*item.second);
    }
    candidate->getCurrentStateNonConst().clearAttachedBodies();
    if(!candidate->setPlanningSceneDiffMsg(delta))throw std::invalid_argument("SCENE_DIFF_LOAD_FAILED");
    // Apply world removals before attaching the same payload ID. MoveIt
    // processes robot_state before world in a combined diff; attaching first
    // implicitly removes the object and makes the subsequent REMOVE fail.
    moveit_msgs::msg::PlanningScene state_delta;state_delta.is_diff=true;
    state_delta.robot_state=message.robot_state;
    if(!candidate->setPlanningSceneDiffMsg(state_delta))throw std::invalid_argument("SCENE_STATE_LOAD_FAILED");
    candidate->getAllowedCollisionMatrixNonConst()=collision_detection::AllowedCollisionMatrix(message.allowed_collision_matrix);
    candidate->setName(message.name);candidate->decoupleParent();
  } else {
    candidate=std::make_shared<planning_scene::PlanningScene>(model_);
    if(!candidate->setPlanningSceneMsg(message))throw std::invalid_argument("SCENE_LOAD_FAILED");
  }
  luggage_planning::requireToolArmSelfCollisionChecked(*candidate);
  // Commit only after complete validation. A rejected replacement cannot corrupt the owner.
  scene_=candidate;message_=std::move(message);raw_=raw;observation_identity_=observation;
  identity_=sha256(model_sha_+":"+observation+":"+expected_sha);++generation_;
  return false;
}
SceneOwner::SceneOwner(moveit::core::RobotModelConstPtr model, std::string identity)
    : model_(std::move(model)), model_sha_(std::move(identity)) {
  group_=model_->getJointModelGroup("elfin_arm");tool_=model_->getLinkModel("suction_contact_frame");
  tool_arm_pairs_=collision_detection::AllowedCollisionMatrix(model_->getLinkModelNamesWithCollisionGeometry(),true);
  for (const auto* tool : luggage_planning::kToolCollisionLinks)
    for (const auto* arm : luggage_planning::kMovingArmCollisionLinks) tool_arm_pairs_.setEntry(tool,arm,false);
}
moveit_msgs::msg::PlanningScene SceneOwner::message() const {
  if (!scene_) throw std::logic_error("SCENE_NOT_ACQUIRED");
  moveit_msgs::msg::PlanningScene result;scene_->getPlanningSceneMsg(result);return result;
}
std::unique_ptr<SceneOwner> SceneOwner::phase(const moveit_msgs::msg::PlanningScene& message,
                                            const std::string& identity) const {
  auto result=std::unique_ptr<SceneOwner>(new SceneOwner(model_,model_sha_));
  if(scene_) {
    result->scene_=scene_->diff();result->scene_->decoupleParent();result->message_=message_;
    result->raw_=raw_;result->observation_identity_=observation_identity_;result->identity_=identity_;
  }
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().serialize_message(&message,&serialized);
  const auto& wire=serialized.get_rcl_serialized_message();
  std::string raw(reinterpret_cast<const char*>(wire.buffer),wire.buffer_length);
  result->acquire(raw,sha256(raw),model_sha_,identity);
  return result;
}
bool SceneOwner::in_bounds(const Joints& q) const {
  for (double value : q) if (!std::isfinite(value)) return false;
  moveit::core::RobotState state(model_);state.setToDefaultValues();
  state.setJointGroupPositions(group_,q.data());state.update();
  return state.satisfiesBounds(group_,0.);
}
Pose SceneOwner::tool_pose(const Joints& q) const {
  if (!in_bounds(q)) throw std::invalid_argument("RAW_JOINT_BOUNDS");
  moveit::core::RobotState state(model_);state.setToDefaultValues();
  state.setJointGroupPositions(group_,q.data());state.update();
  return state.getGlobalLinkTransform(tool_);
}
Eigen::MatrixXd SceneOwner::jacobian(const Joints& q) const {
  moveit::core::RobotState state(model_);state.setToDefaultValues();
  state.setJointGroupPositions(group_,q.data());state.update();
  Eigen::MatrixXd result;
  if (!state.getJacobian(group_,tool_,Vector3::Zero(),result)) throw std::runtime_error("JACOBIAN_FAILED");
  // MoveIt expresses this Jacobian in the parent frame of the group's root
  // joint. Our FK targets/errors are world-rooted; the cell's base is rotated.
  const auto* reference=group_->getJointModels().front()->getParentLinkModel();
  if (reference) {
    const Eigen::Matrix3d world_from_reference=state.getGlobalLinkTransform(reference).linear();
    result.topRows(3)=(world_from_reference*result.topRows(3)).eval();
    result.bottomRows(3)=(world_from_reference*result.bottomRows(3)).eval();
  }
  return result;
}
StateCheck SceneOwner::check(const Joints& q, double margin, bool exact_distance) const {
  if (!scene_) throw std::logic_error("SCENE_NOT_ACQUIRED");
  if (!std::isfinite(margin) || margin<0.) throw std::invalid_argument("NEGATIVE_SAFETY_MARGIN");
  if (!in_bounds(q)) return {false,-INFINITY,"RAW_JOINT_BOUNDS"};
  moveit::core::RobotState state(scene_->getCurrentState());
  state.setJointGroupPositions(group_,q.data());state.update();
  collision_detection::DistanceRequest distance_request;
  distance_request.type=collision_detection::DistanceRequestTypes::GLOBAL;
  distance_request.acm=&tool_arm_pairs_;distance_request.enable_signed_distance=true;
  const double threshold=std::max(.002,margin)+1e-12;
  if(!exact_distance)distance_request.distance_threshold=threshold;
  distance_request.group_name="elfin_arm";distance_request.enableGroup(model_);
  collision_detection::DistanceResult distance;
  scene_->getCollisionEnvUnpadded()->distanceSelf(distance_request,distance,state);
  const double minimum=exact_distance?distance.minimum_distance.distance:
      std::min(threshold,distance.minimum_distance.distance);
  if (!std::isfinite(minimum) || minimum < margin)
    return {false,minimum,"TOOL_ARM_RAW_MARGIN"};
  collision_detection::CollisionRequest request;request.group_name="elfin_arm";
  collision_detection::CollisionResult result;
  luggage_planning::checkCollisionWithTolerance(*scene_,request,result,state);
  return {!result.collision,minimum,result.collision?"SCENE_COLLISION":"VALID"};
}
}  // namespace luggage_decision_core
