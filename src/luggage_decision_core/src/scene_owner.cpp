#include <luggage_planning/pickup_departure.hpp>
#include "luggage_decision_core/scene_owner.hpp"
#include <luggage_planning/tool_arm_acm_policy.hpp>
#include <luggage_planning/collision_policy.hpp>
#include <rclcpp/serialization.hpp>
#include <urdf_parser/urdf_parser.h>
#include <moveit/robot_model/revolute_joint_model.h>
#include <srdfdom/model.h>
#include <cstring>
#include <limits>
#include <set>
#include <map>
#include <algorithm>
#include <chrono>
#include <geometric_shapes/shape_operations.h>

namespace luggage_decision_core {
thread_local CheckBreakdown* CheckBreakdown::active_ = nullptr;
thread_local CheckBreakdown::StageMember CheckBreakdown::current_ = &CheckBreakdown::geometry;
CheckBreakdown::CheckBreakdown() : previous_(active_) { active_ = this; }
CheckBreakdown::~CheckBreakdown() { active_ = previous_; }
CheckBreakdown::Scope::Scope(StageMember stage) : previous_(current_) {
  current_ = stage;
}
CheckBreakdown::Scope::~Scope() { current_ = previous_; }

namespace {
using Clock = std::chrono::steady_clock;

struct CheckWallTimer {
  SceneCheckCounters& counters;
  CheckBreakdown::Stage* stage;
  Clock::time_point start = Clock::now();
  std::size_t exact_before = counters.exact_distance_queries;
  ~CheckWallTimer() {
    const double wall = std::chrono::duration<double>(Clock::now() - start).count();
    counters.check_wall_s += wall;
    if (!stage) return;
    ++stage->checks;
    stage->check_wall_s += wall;
    if (counters.exact_distance_queries != exact_before) {
      ++stage->exact_distance_queries;
      stage->exact_check_s += wall;
    }
  }
};

struct QueryTimer {
  double* seconds;
  Clock::time_point start;
  explicit QueryTimer(double* total) : seconds(total) {
    if (seconds) start = Clock::now();
  }
  ~QueryTimer() {
    if (seconds) *seconds += std::chrono::duration<double>(Clock::now() - start).count();
  }
};

bool single_world_box(const moveit_msgs::msg::CollisionObject& object) {
  return object.header.frame_id=="world" && object.primitives.size()==1 &&
      object.primitives.front().type==shape_msgs::msg::SolidPrimitive::BOX &&
      object.primitive_poses.size()==1 && object.meshes.empty() && object.planes.empty() &&
      object.subframe_names.empty() && object.subframe_poses.empty();
}
bool same_box_pose(const geometry_msgs::msg::Pose& a, const geometry_msgs::msg::Pose& b) {
  if (a.position!=b.position) return false;
  const auto& q=a.orientation;
  const auto& r=b.orientation;
  // MoveIt's quaternion -> rotation matrix -> quaternion conversion can
  // reverse the sign and round individual components of a unit quaternion.
  constexpr double roundoff=8.*std::numeric_limits<double>::epsilon();
  const Eigen::Vector4d u(q.x,q.y,q.z,q.w),v(r.x,r.y,r.z,r.w);
  return std::abs(u.squaredNorm()-1.)<=roundoff && std::abs(v.squaredNorm()-1.)<=roundoff &&
      std::min((u-v).norm(),(u+v).norm())<=roundoff;
}
double shape_radius(const std::vector<shapes::ShapeConstPtr>& shapes,
                    const EigenSTL::vector_Isometry3d& poses) {
  double extent=0.;
  for (std::size_t i=0;i<shapes.size();++i) {
    // Infinite/unsupported geometry must disable reuse, not supply a guessed radius.
    if (shapes[i]->type==shapes::PLANE || shapes[i]->type==shapes::OCTREE) return INFINITY;
    Eigen::Vector3d center;double radius=INFINITY;
    shapes::computeShapeBoundingSphere(shapes[i].get(),center,radius);
    if (!center.allFinite() || !std::isfinite(radius) || radius<0.) return INFINITY;
    extent=std::max(extent,(poses.at(i)*center).norm()+radius);
  }
  return extent;
}
// A point on a descendant link moves at most radius * abs(delta angle).
// The radius is the shape's enclosing sphere plus every downstream joint
// origin translation. Triangle inequality makes it independent of posture.
Joints link_motion(const moveit::core::LinkModel* link, double radius,
                   const std::vector<std::string>& variables) {
  Joints result{};
  while (link) {
    const auto* joint=link->getParentJointModel();
    if (!joint) break;
    if (joint->getType()!=moveit::core::JointModel::FIXED) {
      if (joint->getType()!=moveit::core::JointModel::REVOLUTE || joint->getVariableCount()!=1 || joint->getMimic())
        return {INFINITY,INFINITY,INFINITY,INFINITY,INFINITY,INFINITY};
      auto found=std::find(variables.begin(),variables.end(),joint->getVariableNames().front());
      if (found!=variables.end()) result[std::distance(variables.begin(),found)]=radius;
    }
    radius+=link->getJointOriginTransform().translation().norm();
    link=joint->getParentLinkModel();
  }
  return result;
}
}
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
  initialize_model_queries();
}
void SceneOwner::initialize_model_queries() {
  const auto& variables=group_->getVariableNames();
  for (std::size_t i=0;i<6;++i) {
    const auto& bounds=model_->getVariableBounds(variables[i]);
    lower_bounds_[i]=bounds.position_bounded_?bounds.min_position_:-INFINITY;
    upper_bounds_[i]=bounds.position_bounded_?bounds.max_position_:INFINITY;
  }
  std::map<std::string,Joints> radii;
  motion_bound_available_=true;
  for (const auto* link : model_->getLinkModelsWithCollisionGeometry()) {
    const auto radius=shape_radius(link->getShapes(),link->getCollisionOriginTransforms());
    auto bound=link_motion(link,radius,variables);
    radii.emplace(link->getName(),bound);
    for (std::size_t j=0;j<6;++j) {
      motion_bound_available_ &= std::isfinite(bound[j]);
      maximum_link_motion_[j]=std::max(maximum_link_motion_[j],bound[j]);
    }
  }
  std::size_t pair=0;
  for (const auto* tool : luggage_planning::kToolCollisionLinks)
    for (const auto* arm : luggage_planning::kMovingArmCollisionLinks) {
      if (!radii.count(tool) || !radii.count(arm)) {motion_bound_available_=false;continue;}
      for (std::size_t j=0;j<6;++j) {
        const double a=radii.at(tool)[j],b=radii.at(arm)[j];
        // A shared ancestor moves both bodies rigidly and preserves their distance.
        pair_motion_bounds_[pair][j]=(a>0. && b>0.)?0.:a+b;
      }
      ++pair;
    }
}
void SceneOwner::reset_query_state() {
  path_bounds_.reset();
  endpoint_knot_.reset();
  scratch_=std::make_unique<moveit::core::RobotState>(scene_->getCurrentState());
  counters_={};attachment_motion_bound_={};attachment_bound_available_=true;
  std::vector<const moveit::core::AttachedBody*> bodies;
  scratch_->getAttachedBodies(bodies);
  proof_identity_={identity_,model_sha_,observation_identity_,identity_,identity_,{},planning_margin_m_};
  std::copy_n(group_->getVariableNames().begin(),6,proof_identity_.variables.begin());
  path_bounds_available_=bodies.size()<=1;
  Joints maximum_attachment_motion{};
  for (const auto* body : bodies) {
    const auto radius=shape_radius(body->getShapes(),body->getShapePosesInLinkFrame());
    const auto bound=link_motion(body->getAttachedLink(),radius,group_->getVariableNames());
    for (std::size_t j=0;j<6;++j) {
      attachment_bound_available_ &= std::isfinite(bound[j]);
      maximum_attachment_motion[j]=std::max(maximum_attachment_motion[j],bound[j]);
    }
  }
  if (!bodies.empty()) for (std::size_t j=0;j<6;++j)
    attachment_motion_bound_[j]=maximum_attachment_motion[j]+
        std::max(maximum_attachment_motion[j],maximum_link_motion_[j]);
}
moveit::core::RobotState& SceneOwner::set_scratch(const Joints& q) const {
  if (!scratch_) {
    scratch_=std::make_unique<moveit::core::RobotState>(model_);
    scratch_->setToDefaultValues();
  }
  scratch_->setJointGroupPositions(group_,q.data());scratch_->update();return *scratch_;
}
bool SceneOwner::acquire(const std::string& raw, const std::string& expected_sha,
                         const std::string& model_sha, const std::string& observation) {
  std::lock_guard<std::mutex> lock(query_mutex_);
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
  auto placed=std::make_shared<PlacedBoxPoses>();
  for (const auto& object : message.world.collision_objects)
    if ((object.id.rfind("joint-operation-placed:",0)==0 ||
         object.id.rfind("placement-prior-occ-voxel-",0)==0) &&
        single_world_box(object) && object.pose==geometry_msgs::msg::Pose{})
      placed->emplace(object.id,object.primitive_poses.front());
  // Commit only after complete validation. A rejected replacement cannot corrupt the owner.
  placed_box_poses_=std::move(placed);
  scene_=candidate;message_=std::move(message);raw_=raw;observation_identity_=observation;
  identity_=sha256(model_sha_+":"+observation+":"+expected_sha);++generation_;
  reset_query_state();
  return false;
}
SceneOwner::SceneOwner(const SceneOwner& base, int)
    : model_(base.model_), group_(base.group_), tool_(base.tool_), planning_margin_m_(base.planning_margin_m_),
      placed_box_poses_(base.placed_box_poses_), tool_arm_pairs_(base.tool_arm_pairs_),
      model_sha_(base.model_sha_), lower_bounds_(base.lower_bounds_), upper_bounds_(base.upper_bounds_),
      pair_motion_bounds_(base.pair_motion_bounds_), maximum_link_motion_(base.maximum_link_motion_),
      motion_bound_available_(base.motion_bound_available_) {}
std::optional<Bounds> SceneOwner::pedestal_bounds_world() const {
  if (!scene_) throw std::logic_error("SCENE_NOT_ACQUIRED");
  const auto object=scene_->getWorld()->getObject("robot_pedestal");
  if (!object || object->shapes_.empty()) return std::nullopt;
  Bounds bounds{Vector3::Constant(INFINITY),Vector3::Constant(-INFINITY)};
  for (std::size_t i=0;i<object->shapes_.size();++i) {
    const auto* box=dynamic_cast<const shapes::Box*>(object->shapes_[i].get());
    if (!box) return std::nullopt;
    const auto part=oriented_bounds(object->global_shape_poses_.at(i),
                                   Vector3(box->size[0],box->size[1],box->size[2]));
    bounds.lower=bounds.lower.cwiseMin(part.lower);
    bounds.upper=bounds.upper.cwiseMax(part.upper);
  }
  return bounds;
}
moveit_msgs::msg::PlanningScene SceneOwner::message() const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  if (!scene_) throw std::logic_error("SCENE_NOT_ACQUIRED");
  moveit_msgs::msg::PlanningScene result;
  scene_->getPlanningSceneMsg(result);
  // MoveIt folds a single primitive's transform into an identity parent.
  // Restore the split only for identical positions and rotation up to roundoff.
  for (auto& object : result.world.collision_objects) {
    const auto prior=placed_box_poses_->find(object.id);
    if (prior==placed_box_poses_->end() || !single_world_box(object) ||
        object.primitive_poses.front()!=geometry_msgs::msg::Pose{} ||
        !same_box_pose(object.pose,prior->second)) continue;
    object.pose=geometry_msgs::msg::Pose{};
    object.primitive_poses.front()=prior->second;
  }
  return result;
}
namespace {
void require_planning_margin(double margin) {
  if (!std::isfinite(margin) || margin<.002)
    throw std::invalid_argument("INVALID_TOOL_ARM_PLANNING_MARGIN");
}
}
std::unique_ptr<SceneOwner> SceneOwner::phase(const moveit_msgs::msg::PlanningScene& message,
                                            const std::string& identity, double planning_margin_m) const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  require_planning_margin(planning_margin_m);
  auto result=std::unique_ptr<SceneOwner>(new SceneOwner(*this,0));
  result->planning_margin_m_=planning_margin_m;
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().serialize_message(&message,&serialized);
  const auto& wire=serialized.get_rcl_serialized_message();
  std::string raw(reinterpret_cast<const char*>(wire.buffer),wire.buffer_length);
  result->acquire(raw,sha256(raw),model_sha_,identity);
  return result;
}
std::unique_ptr<SceneOwner> SceneOwner::payload_phase(const moveit_msgs::msg::CollisionObject& payload,
    const std::optional<moveit_msgs::msg::AttachedCollisionObject>& attached, const std::string& identity,
    double planning_margin_m) const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  require_planning_margin(planning_margin_m);
  if (!scene_) throw std::logic_error("SCENE_NOT_ACQUIRED");
  if (payload.id.empty() || identity.empty() || payload.operation!=moveit_msgs::msg::CollisionObject::ADD)
    throw std::invalid_argument("PAYLOAD_PHASE_INVALID");
  // A payload name cannot overwrite a robot link or weaken a protected pair.
  if (model_->hasLinkModel(payload.id)) throw std::invalid_argument("PAYLOAD_ID_IS_ROBOT_LINK");
  if (attached && (attached->object.id!=payload.id || attached->link_name!="suction_contact_frame" ||
      attached->touch_links!=std::vector<std::string>{"suction_panel","suction_contact_frame"}))
    throw std::invalid_argument("PAYLOAD_TOUCH_LINKS_INVALID");
  std::vector<const moveit::core::AttachedBody*> bodies;
  scene_->getCurrentState().getAttachedBodies(bodies);
  if (!bodies.empty()) throw std::invalid_argument("UNLOADED_REQUEST_REQUIRED");
  auto result=std::unique_ptr<SceneOwner>(new SceneOwner(*this,0));
  result->planning_margin_m_=planning_margin_m;
  result->scene_=scene_->diff();
  // Remove before attach: MoveIt's state-first combined diff otherwise tries
  // to remove a world object already consumed by attachment processing.
  if (result->scene_->getWorld()->hasObject(payload.id))
    result->scene_->getWorldNonConst()->removeObject(payload.id);
  if (attached) {
    if (!result->scene_->processAttachedCollisionObjectMsg(*attached))
      throw std::invalid_argument("PAYLOAD_ATTACH_FAILED");
  } else if (!result->scene_->processCollisionObjectMsg(payload))
    throw std::invalid_argument("PAYLOAD_WORLD_FAILED");
  auto& acm=result->scene_->getAllowedCollisionMatrixNonConst();
  acm.setEntry(payload.id,false);
  acm.setDefaultEntry(payload.id,false);
  acm.setEntry(payload.id,"suction_panel",true);
  acm.setEntry(payload.id,"suction_contact_frame",true);
  luggage_planning::requireToolArmSelfCollisionChecked(*result->scene_);
  // Scene diff owns changed bodies/ACM and retains an immutable parent scene.
  // No caller message or mutable PlanningScene pointer escapes this boundary.
  result->identity_=sha256(identity_+":"+std::to_string(generation_)+":"+
      std::to_string(++next_phase_id_)+":"+identity);
  result->observation_identity_=observation_identity_;
  result->generation_=generation_;
  result->reset_query_state();
  return result;
}
std::unique_ptr<SceneOwner> SceneOwner::alignment_phase(const std::string& pickup_id,
                                                        double planning_margin_m) const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  require_planning_margin(planning_margin_m);
  if(!scene_ || !scene_->getWorld()->hasObject(pickup_id) || model_->hasLinkModel(pickup_id))
    throw std::invalid_argument("ALIGNMENT_PICKUP_REQUIRED");
  auto result=std::unique_ptr<SceneOwner>(new SceneOwner(*this,0));
  result->planning_margin_m_=planning_margin_m;
  result->scene_=scene_->diff();
  auto& acm=result->scene_->getAllowedCollisionMatrixNonConst();
  acm.setEntry(pickup_id,"suction_panel",false);
  acm.setEntry(pickup_id,"suction_contact_frame",false);
  const auto objects=result->scene_->getWorld()->getObjectIds();
  for(const auto& id : objects)for(const auto& link : model_->getLinkModelNames()) {
    if(id=="robot_pedestal" && link=="elfin_base")continue;
    collision_detection::AllowedCollision::Type permission;
    if(acm.getAllowedCollision(id,link,permission) && permission!=collision_detection::AllowedCollision::NEVER)
      throw std::invalid_argument("ALIGNMENT_WORLD_CONTACT_FORBIDDEN");
  }
  luggage_planning::requireToolArmSelfCollisionChecked(*result->scene_);
  result->identity_=sha256(identity_+":align:"+pickup_id);
  result->observation_identity_=observation_identity_;
  result->generation_=generation_;
  result->reset_query_state();
  return result;
}
std::unique_ptr<SceneOwner> SceneOwner::lift_phase(const std::string& payload,
    const luggage_planning::PickupDeparture::Descriptor& descriptor) const {
  const auto snapshot=message();
  std::lock_guard<std::mutex> lock(query_mutex_);
  const auto* body=scene_->getCurrentState().getAttachedBody(payload);
  if (descriptor.support_object_id!="pickup_platform" || !body ||
      body->getAttachedLinkName()!="suction_contact_frame" || body->getShapes().size()!=1 ||
      body->getShapes()[0]->type!=shapes::BOX || body->getShapePoses().size()!=1)
    throw std::invalid_argument("PICKUP_SUPPORT_ATTACHED_BOX_REQUIRED");
  const auto* box=static_cast<const shapes::Box*>(body->getShapes()[0].get());
  std::array<double,3> size{box->size[0],box->size[1],box->size[2]};
  auto lift=std::unique_ptr<SceneOwner>(new SceneOwner(*this,0));
  lift->departure_=std::make_shared<luggage_planning::PickupDeparture>(descriptor,snapshot,size,body->getPose()*body->getShapePoses()[0]);
  lift->lift_payload_=payload;
  lift->identity_=sha256(identity_+":pick_lift");
  lift->observation_identity_=observation_identity_;
  lift->generation_=generation_;
  lift->scene_=scene_;
  lift->reset_query_state();
  return lift;
}
bool SceneOwner::observe_lift(const Joints& q, bool last_sample) {
  return departure_ && departure_->observe(tool_pose(q)) && (!last_sample || departure_->finished());
}
bool SceneOwner::has_attached_bodies() const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  if (!scene_) throw std::logic_error("SCENE_NOT_ACQUIRED");
  std::vector<const moveit::core::AttachedBody*> bodies;
  scene_->getCurrentState().getAttachedBodies(bodies);return !bodies.empty();
}
SceneCheckCounters SceneOwner::check_counters() const {
  std::lock_guard<std::mutex> lock(query_mutex_);return counters_;
}
bool SceneOwner::in_bounds(const Joints& q) const {
  for (std::size_t i=0;i<6;++i)
    if (!std::isfinite(q[i]) || q[i]<lower_bounds_[i] || q[i]>upper_bounds_[i]) return false;
  return true;
}
std::optional<WristReach> SceneOwner::wrist_reach() const {
  using Joint = moveit::core::JointModel;
  const auto& joints=group_->getActiveJointModels();
  if (joints.size()!=6) return std::nullopt;
  moveit::core::RobotState state(model_);
  state.setToDefaultValues();
  state.update();
  const auto* link=tool_;
  std::array<Vector3,6> centers,axes;
  std::size_t remaining=joints.size();
  while (link) {
    const auto* joint=link->getParentJointModel();
    if (!joint) break;
    if (joint->getType()!=Joint::FIXED) {
      if (!remaining || joint!=joints[remaining-1] || joint->getType()!=Joint::REVOLUTE)
        return std::nullopt;
      const Pose& pose=state.getGlobalLinkTransform(link);
      centers[--remaining]=pose.translation();
      axes[remaining]=pose.linear()*static_cast<const moveit::core::RevoluteJointModel*>(joint)->getAxis();
    }
    link=link->getParentLinkModel();
  }
  if (remaining || axes[1].cross(axes[2]).norm()>1e-12 ||
      axes[1].cross(axes[3]).norm()>1e-12) return std::nullopt;

  const Vector3 axis=axes[1].normalized();
  double radial=0.;
  for (std::size_t i=0;i<4;++i) radial+=axis.cross(centers[i+1]-centers[i]).norm();
  const double axial=axis.dot(centers[4]-centers[0]);
  const Vector3 wrist=state.getGlobalLinkTransform(tool_).inverse()*centers[5];
  const double tolerance=1e-5+1e-4*wrist.norm()+1e-8;
  const double radius=std::hypot(radial,axial)+(centers[5]-centers[4]).norm()+tolerance;
  return WristReach{centers[0],wrist,radius};
}

Pose SceneOwner::tool_pose(const Joints& q) const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  if (!in_bounds(q)) throw std::invalid_argument("RAW_JOINT_BOUNDS");
  auto& state=set_scratch(q);
  return state.getGlobalLinkTransform(tool_);
}
Eigen::MatrixXd SceneOwner::jacobian(const Joints& q) const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  if (!in_bounds(q)) throw std::invalid_argument("RAW_JOINT_BOUNDS");
  auto& state=set_scratch(q);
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
double SceneOwner::endpoint_lower_bound(const Joints& q) const {
  if (!motion_bound_available_ || !attachment_bound_available_ || !endpoint_knot_)
    return -INFINITY;
  const auto& [knot,distance]=*endpoint_knot_;
  double maximum_motion=0.;
  for (const auto& pair : pair_motion_bounds_) {
    double motion=0.;
    for (std::size_t j=0;j<6;++j) motion+=pair[j]*std::abs(q[j]-knot[j]);
    maximum_motion=std::max(maximum_motion,motion);
  }
  // FCL's raw query may also include attached bodies absent from the private
  // all-model-link ACM. Cover those pairs as well without changing audit semantics.
  double attachment_motion=0.;
  for (std::size_t j=0;j<6;++j) attachment_motion+=attachment_motion_bound_[j]*std::abs(q[j]-knot[j]);
  maximum_motion=std::max(maximum_motion,attachment_motion);
  return distance-maximum_motion*(1.+1e-12)-1e-12;
}

double SceneOwner::path_lower_bound(const Joints& q, const moveit::core::RobotState& state) const {
  if (!path_bounds_available_) return -INFINITY;
  if (!path_bounds_) {
    path_bounds_.emplace(state,proof_identity_);
    return -INFINITY;
  }
  return path_bounds_->evaluate(state,proof_identity_,q);
}

StateCheck SceneOwner::check(const Joints& q, double margin, bool exact_distance) const {
  std::lock_guard<std::mutex> lock(query_mutex_);
  const auto kind=CheckBreakdown::current_;
  auto* stage=CheckBreakdown::active_ ? &(CheckBreakdown::active_->*kind) : nullptr;
  const CheckWallTimer wall{counters_,stage};
  if (!scene_) throw std::logic_error("SCENE_NOT_ACQUIRED");
  if (!std::isfinite(margin) || margin<0.) throw std::invalid_argument("NEGATIVE_SAFETY_MARGIN");
  {
    const QueryTimer timer(stage ? &stage->bounds_s : nullptr);
    if (!in_bounds(q)) {
      if (stage) ++stage->bounds_rejects;
      return {false,-INFINITY,"RAW_JOINT_BOUNDS"};
    }
  }
  auto& state=set_scratch(q);
  collision_detection::CollisionRequest request;request.group_name="elfin_arm";
  collision_detection::CollisionResult result;
  const auto* acm=&scene_->getAllowedCollisionMatrix();
  std::optional<collision_detection::AllowedCollisionMatrix> support_contacts;
  if (departure_) {
    const auto& tool=state.getGlobalLinkTransform(tool_);
    if (!departure_->permits(tool)) return {false,-INFINITY,"PICKUP_SUPPORT_GEOMETRY"};
    if (departure_->overlap(tool)) {
      support_contacts.emplace(*acm);
      support_contacts->setEntry(lift_payload_,departure_->support_id(),true);
      acm=&*support_contacts;
    }
  }
  ++counters_.boolean_queries;
  if (stage) ++stage->boolean_queries;
  {
    const QueryTimer timer(stage ? &stage->boolean_s : nullptr);
    scene_->checkCollision(request,result,state,*acm);
  }
  if (stage) ++stage->distance_queries;
  double minimum=-INFINITY;
  const bool endpoint=kind==&CheckBreakdown::endpoint;
  if (!exact_distance && margin!=proof_identity_.margin) {
    path_bounds_.reset();
    endpoint_knot_.reset();
  }
  const bool bounded=!exact_distance && margin==proof_identity_.margin;
  if (bounded) {
    if (stage) ++stage->proof_attempts;
    const QueryTimer timer(stage ? &stage->proof_s : nullptr);
    const double lower=endpoint ? endpoint_lower_bound(q) : path_lower_bound(q,state);
    if (std::isfinite(lower) && lower>=margin) {
      minimum=lower;
      ++counters_.distance_bound_hits;
      if (stage) ++stage->distance_bound_hits;
    }
  }
  if (!std::isfinite(minimum)) {
    collision_detection::DistanceRequest distance_request;
    distance_request.type=collision_detection::DistanceRequestTypes::GLOBAL;
    distance_request.acm=&tool_arm_pairs_;distance_request.enable_signed_distance=true;
    distance_request.group_name="elfin_arm";distance_request.enableGroup(model_);
    collision_detection::DistanceResult distance;
    const auto& environment=scene_->getCollisionEnvUnpadded();
    ++counters_.exact_distance_queries;
    {
      const QueryTimer timer(stage ? &stage->distance_self_s : nullptr);
      environment->distanceSelf(distance_request,distance,state);
    }
    minimum=distance.minimum_distance.distance;
    // Only a separated knot may prove subsequent positive clearance. A signed
    // penetration depth is not used as a Hausdorff-distance certificate.
    if (bounded && endpoint) {
      endpoint_knot_.reset();
      if (std::isfinite(minimum) && minimum>0. && minimum<std::numeric_limits<double>::max())
        endpoint_knot_=std::make_pair(q,minimum);
    } else if (bounded && path_bounds_) {
      path_bounds_->remember_exact(q,minimum);
    }
  }
  if (!std::isfinite(minimum) || minimum < margin)
    return {false,minimum,"TOOL_ARM_RAW_MARGIN"};
  if (result.collision) {
    ++counters_.tolerant_queries;
    if (stage) ++stage->tolerant_queries;
    const QueryTimer timer(stage ? &stage->tolerant_s : nullptr);
    luggage_planning::checkCollisionWithTolerance(*scene_,request,result,state,*acm);
  }
  return {!result.collision,minimum,result.collision?"SCENE_COLLISION":"VALID"};
}
}  // namespace luggage_decision_core
