#include "luggage_decision_core/phase_scenes.hpp"
#include "luggage_decision_core/route.hpp"
#include <luggage_msgs/srv/validate_route_v2.hpp>
#include <rclcpp/serialization.hpp>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <thread>
#include <atomic>
#include <cstring>
#include <algorithm>
#include <filesystem>
#include <sstream>
#include <iomanip>

namespace core=luggage_decision_core;
void require(bool value,const char* reason) {if (!value) throw std::runtime_error(reason);}
std::string read(const char* path) {
  std::ifstream input(path,std::ios::binary);
  if (!input) throw std::runtime_error("FIXTURE_MISSING");
  return {std::istreambuf_iterator<char>(input),std::istreambuf_iterator<char>()};
}
template<class T> T decode(const std::string& raw) {
  rclcpp::SerializedMessage wire(raw.size());auto& data=wire.get_rcl_serialized_message();
  std::memcpy(data.buffer,raw.data(),raw.size());data.buffer_length=raw.size();
  T result;rclcpp::Serialization<T>().deserialize_message(&wire,&result);return result;
}
std::string encode(const moveit_msgs::msg::PlanningScene& message) {
  rclcpp::SerializedMessage wire;rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().serialize_message(&message,&wire);
  const auto& data=wire.get_rcl_serialized_message();return {reinterpret_cast<const char*>(data.buffer),data.buffer_length};
}
void acquire(core::SceneOwner& owner,const moveit_msgs::msg::PlanningScene& message,const std::string& observation) {
  const auto raw=encode(message);owner.acquire(raw,core::sha256(raw),owner.model_sha(),observation);
}
void parity(core::SceneOwner& owner,const core::Joints& q,double margin=.002) {
  const auto bounded=owner.check(q,margin,false), exact=owner.check(q,margin,true);
  require(bounded.valid==exact.valid,"BOUNDED_EXACT_VALIDITY_PARITY");
  require(bounded.tool_arm_raw_minimum_m<=exact.tool_arm_raw_minimum_m+1e-10,"BOUND_OVERSTATES_DISTANCE");
}
bool same_pose_geometry(const geometry_msgs::msg::Pose& a,const geometry_msgs::msg::Pose& b) {
  const core::Vector3 pa(a.position.x,a.position.y,a.position.z),pb(b.position.x,b.position.y,b.position.z);
  Eigen::Quaterniond qa(a.orientation.w,a.orientation.x,a.orientation.y,a.orientation.z);
  Eigen::Quaterniond qb(b.orientation.w,b.orientation.x,b.orientation.y,b.orientation.z);
  if (!pa.allFinite() || !pb.allFinite() || !qa.coeffs().allFinite() || !qb.coeffs().allFinite() ||
      !std::isfinite(qa.norm()) || !std::isfinite(qb.norm()) || qa.norm()==0. || qb.norm()==0.) return false;
  qa.normalize();qb.normalize();
  // scene_controls02 measured 1e-16 quaternion renormalization on the pedestal.
  // Compare all rotation-matrix entries, including equivalent quaternion signs.
  constexpr double rounding_tolerance=1e-12;
  return (pa-pb).cwiseAbs().maxCoeff()<=rounding_tolerance &&
      (qa.toRotationMatrix()-qb.toRotationMatrix()).cwiseAbs().maxCoeff()<=rounding_tolerance;
}
bool same_pose_geometry(const std::vector<geometry_msgs::msg::Pose>& a,const std::vector<geometry_msgs::msg::Pose>& b) {
  if (a.size()!=b.size()) return false;
  for (std::size_t i=0;i<a.size();++i) if (!same_pose_geometry(a[i],b[i])) return false;
  return true;
}
bool same_object_geometry(const moveit_msgs::msg::CollisionObject& a,const moveit_msgs::msg::CollisionObject& b) {
  if (!same_pose_geometry(a.pose,b.pose) || !same_pose_geometry(a.primitive_poses,b.primitive_poses) ||
      !same_pose_geometry(a.mesh_poses,b.mesh_poses) || !same_pose_geometry(a.plane_poses,b.plane_poses) ||
      !same_pose_geometry(a.subframe_poses,b.subframe_poses)) return false;
  auto normalized=a;
  normalized.pose=b.pose;normalized.primitive_poses=b.primitive_poses;normalized.mesh_poses=b.mesh_poses;
  normalized.plane_poses=b.plane_poses;normalized.subframe_poses=b.subframe_poses;
  // IDs, frames, dimensions, mesh vertices/triangles, plane coefficients,
  // operation, metadata and vector sizes still require exact equality.
  return normalized==b;
}
using WorldObjects=std::map<std::string,moveit_msgs::msg::CollisionObject>;
bool same_world_geometry(const WorldObjects& a,const WorldObjects& b) {
  if (a.size()!=b.size()) return false;
  for (const auto& [id,object] : a) {
    const auto found=b.find(id);
    if (found==b.end() || !same_object_geometry(object,found->second)) return false;
  }
  return true;
}
bool same_attachment_geometry(const std::vector<moveit_msgs::msg::AttachedCollisionObject>& a,
                              const std::vector<moveit_msgs::msg::AttachedCollisionObject>& b) {
  if (a.size()!=b.size()) return false;
  for (std::size_t i=0;i<a.size();++i) {
    if (!same_object_geometry(a[i].object,b[i].object)) return false;
    auto normalized=a[i];normalized.object=b[i].object;
    if (normalized!=b[i]) return false;
  }
  return true;
}
void geometry_comparison_controls() {
  moveit_msgs::msg::CollisionObject original;original.id="geometry_control";original.header.frame_id="world";
  original.pose.orientation.w=std::cos(.35);original.pose.orientation.z=std::sin(.35);
  shape_msgs::msg::SolidPrimitive shape;shape.type=shape_msgs::msg::SolidPrimitive::BOX;shape.dimensions={.3,.2,.1};
  original.primitives={shape};geometry_msgs::msg::Pose local;local.orientation.w=1.;original.primitive_poses={local};
  auto changed=original;changed.pose.orientation.w*=-1.;changed.pose.orientation.z*=-1.;
  require(same_object_geometry(original,changed),"QUATERNION_SIGN_EQUIVALENCE");
  changed=original;changed.pose.orientation.w=std::nextafter(changed.pose.orientation.w,INFINITY);
  require(same_object_geometry(original,changed),"QUATERNION_NORMALIZATION_ROUNDOFF");
  changed=original;changed.pose.position.x+=1e-8;
  require(!same_object_geometry(original,changed),"TRANSLATION_PERTURBATION_UNDETECTED");
  changed=original;changed.pose.orientation.w=std::cos(.35+1e-8);changed.pose.orientation.z=std::sin(.35+1e-8);
  require(!same_object_geometry(original,changed),"ROTATION_PERTURBATION_UNDETECTED");
  changed=original;changed.primitive_poses[0].orientation.z=1e-8;
  require(!same_object_geometry(original,changed),"LOCAL_ROTATION_PERTURBATION_UNDETECTED");
  changed=original;changed.primitives[0].dimensions[0]+=1e-8;
  require(!same_object_geometry(original,changed),"DIMENSION_PERTURBATION_UNDETECTED");
  changed=original;changed.header.frame_id="other_frame";
  require(!same_object_geometry(original,changed),"FRAME_PERTURBATION_UNDETECTED");
  changed=original;changed.pose.orientation.w=0.;changed.pose.orientation.z=0.;
  require(!same_object_geometry(original,changed),"ZERO_QUATERNION_ACCEPTED");
  changed=original;changed.pose.orientation.w=std::numeric_limits<double>::quiet_NaN();
  require(!same_object_geometry(original,changed),"NONFINITE_QUATERNION_ACCEPTED");
  WorldObjects world{{original.id,original}},empty;
  require(!same_world_geometry(world,empty),"MISSING_WORLD_OBJECT_UNDETECTED");
  changed=original;changed.id="different_id";WorldObjects renamed{{changed.id,changed}};
  require(!same_world_geometry(world,renamed),"RENAMED_WORLD_OBJECT_UNDETECTED");
}
void preserve_phase_mismatch(const std::filesystem::path& folder,std::size_t phase,
    const moveit_msgs::msg::PlanningScene& actual,const moveit_msgs::msg::PlanningScene& expected,
    const moveit_msgs::msg::PlanningScene& base) {
  const auto prefix=folder/("phase_"+std::to_string(phase));
  core::write_new_file(prefix.string()+"_actual.cdr",encode(actual));
  core::write_new_file(prefix.string()+"_expected.cdr",encode(expected));
  core::write_new_file(prefix.string()+"_base.cdr",encode(base));
  std::map<std::string,moveit_msgs::msg::CollisionObject> actual_world,expected_world;
  for (const auto& object : actual.world.collision_objects) actual_world.emplace(object.id,object);
  for (const auto& object : expected.world.collision_objects) expected_world.emplace(object.id,object);
  std::ostringstream detail;detail<<std::setprecision(17);
  detail<<"phase="<<phase<<" actual_count="<<actual_world.size()<<" expected_count="<<expected_world.size()<<'\n';
  std::size_t mismatches=0;
  auto pose=[&](const geometry_msgs::msg::Pose& value) {
    detail<<'['<<value.position.x<<','<<value.position.y<<','<<value.position.z<<';'
          <<value.orientation.x<<','<<value.orientation.y<<','<<value.orientation.z<<','<<value.orientation.w<<']';
  };
  for (const auto& [id,a] : actual_world) {
    const auto found=expected_world.find(id);
    if (found!=expected_world.end() && a==found->second) continue;
    if (++mismatches>8) continue;
    detail<<"object="<<id;
    if (found==expected_world.end()) {detail<<" unexpected\n";continue;}
    const auto& e=found->second;
    detail<<" header_equal="<<(a.header==e.header)<<" pose_equal="<<(a.pose==e.pose)
          <<" primitives_equal="<<(a.primitives==e.primitives)<<" primitive_poses_equal="<<(a.primitive_poses==e.primitive_poses)
          <<" meshes_equal="<<(a.meshes==e.meshes)<<" mesh_poses_equal="<<(a.mesh_poses==e.mesh_poses)
          <<" planes_equal="<<(a.planes==e.planes)<<" plane_poses_equal="<<(a.plane_poses==e.plane_poses)
          <<" subframe_names_equal="<<(a.subframe_names==e.subframe_names)
          <<" subframe_poses_equal="<<(a.subframe_poses==e.subframe_poses)<<'\n';
    detail<<"actual_pose=";pose(a.pose);detail<<" expected_pose=";pose(e.pose);detail<<'\n';
    for (std::size_t i=0;i<std::min<std::size_t>(2,std::min(a.primitive_poses.size(),e.primitive_poses.size()));++i) {
      detail<<"primitive="<<i<<" actual=";pose(a.primitive_poses[i]);detail<<" expected=";pose(e.primitive_poses[i]);detail<<'\n';
    }
  }
  for (const auto& [id,object] : expected_world) if (!actual_world.count(id)) {
    if (++mismatches<=8) detail<<"missing_object="<<id<<'\n';
  }
  detail<<"total_mismatches="<<mismatches<<'\n';
  core::write_new_file(prefix.string()+"_mismatch.txt",detail.str());
  std::cerr<<detail.str();
}
void path_proof_controls(core::SceneOwner& owner, const core::Joints& healthy,
                         const core::Joints& collision) {
  namespace proof=core::clearance;
  moveit::core::RobotState state(owner.model());
  state.setToDefaultValues();
  const auto* group=owner.model()->getJointModelGroup("elfin_arm");
  proof::Identity key{owner.identity(),owner.model_sha(),"empty","none","protected",{},.002};
  std::copy_n(group->getVariableNames().begin(),6,key.variables.begin());
  proof::StateBounds bounds(state,key);

  const core::Joints t3_a2_sample_4510{3.379448392870617,-1.5090564271276163,-2.0448118116967904,
                 5.118554613782723,1.5722730706693882,3.379439214061979};
  auto q=t3_a2_sample_4510;
  auto safe_overlap=[&] {
    for (int i=1;i<=100;++i) {
      for (int axis : {4,5,3}) for (double sign : {-1.,1.}) {
        q=t3_a2_sample_4510;
        q[axis]+=sign*.005*i;
        if (!owner.in_bounds(q)) continue;
        state.setJointGroupPositions(group,q.data());
        state.update();
        if (bounds.evaluate(state,key,q)==-INFINITY && owner.check(q).valid)
          return true;
      }
    }
    return false;
  };
  require(safe_overlap(),"SAFE_OVERLAPPING_COVERS_REQUIRED");
  std::cout<<"SAFE_OVERLAP_Q";
  for (double value:q) std::cout<<' '<<std::setprecision(17)<<value;
  std::cout<<std::endl;
  const auto exact=owner.check(q);
  const auto parity_before=owner.check_counters();
  require(!owner.check(collision,.002,false).valid,"PENETRATION_REUSED");
  const auto fallback=owner.check(q,.002,false);
  require(fallback.valid && fallback.tool_arm_raw_minimum_m==exact.tool_arm_raw_minimum_m,
          "OVERLAP_FALSE_REJECTION");
  require(owner.check_counters().exact_distance_queries==parity_before.exact_distance_queries+2,
          "OVERLAP_REQUIRES_EXACT");

  auto stale=[&](proof::Identity changed) {
    bounds.remember_exact(q,exact.tool_arm_raw_minimum_m);
    require(bounds.evaluate(state,key,q)>=.002,"EXPECTED_MOTION_PROOF");
    require(bounds.evaluate(state,changed,q)==-INFINITY,"WRONG_IDENTITY_REUSED");
    require(bounds.evaluate(state,key,q)==-INFINITY,"KNOT_RESTORED_AFTER_MISS");
  };
  for (auto field:{&proof::Identity::model,&proof::Identity::scene,&proof::Identity::phase,
                   &proof::Identity::attachment,&proof::Identity::acm}) {
    auto changed=key;
    changed.*field+="x";
    stale(changed);
  }
  auto reordered=key;
  std::swap(reordered.variables[0],reordered.variables[1]);
  stale(reordered);
  auto stricter=key;
  stricter.margin=.003;
  stale(stricter);
  for (double bad:{0.,-1.,std::numeric_limits<double>::infinity(),
                   std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::max()}) {
    bounds.remember_exact(q,exact.tool_arm_raw_minimum_m);
    bounds.remember_exact(q,bad);
    require(bounds.evaluate(state,key,q)==-INFINITY,"CORRUPT_PROOF_REUSED");
  }

  const auto before=owner.check_counters();
  require(owner.check(q,.002,false).valid,"BOUNDED_REPEAT");
  require(!owner.check(collision).valid,"EXACT_BYPASS");
  require(owner.check(q,.002,false).valid,"EXACT_CHANGED_PATH_CACHE");
  {
    core::CheckBreakdown::Scope endpoint(&core::CheckBreakdown::endpoint);
    require(owner.check(healthy,.002,false).valid,"ENDPOINT_COLD");
  }
  {
    core::CheckBreakdown::Scope timed(&core::CheckBreakdown::timed);
    require(owner.check(q,.002,false).valid,"TIMED_REPEAT");
  }
  owner.check(q,.003,false);
  owner.check(q,.002,false);
  const auto after=owner.check_counters();
  require(after.distance_bound_hits-before.distance_bound_hits==3 &&
          after.exact_distance_queries-before.exact_distance_queries==4 &&
          after.boolean_queries-before.boolean_queries==7,"STAGE_OR_MARGIN_DRIFT");
}

int main(int argc,char** argv) {
  try {
    require(argc==5,"USAGE: scene_fastpath_controls URDF SRDF REQUEST_CDR WITNESSES_TXT");
    geometry_comparison_controls();
    const auto urdf=read(argv[1]),srdf=read(argv[2]);
    const auto request=decode<luggage_msgs::srv::ValidateRouteV2::Request>(read(argv[3]));
    core::SceneOwner owner(urdf,srdf);
    auto original=request.load_state_scenes.at(0);acquire(owner,original,"original");
    const auto* group=owner.model()->getJointModelGroup("elfin_arm");
    moveit::core::RobotState reference(owner.model());reference.setToDefaultValues();
    core::Joints zero{};
    for (std::size_t i=0;i<6;++i) {
      const auto& bounds=owner.model()->getVariableBounds(group->getVariableNames()[i]);
      for (double value : {bounds.min_position_,bounds.max_position_,
          std::nextafter(bounds.min_position_,-INFINITY),std::nextafter(bounds.max_position_,INFINITY),0.}) {
        auto q=zero;q[i]=value;reference.setJointGroupPositions(group,q.data());
        require(owner.in_bounds(q)==reference.satisfiesBounds(group,0.),"CACHED_BOUNDS_PARITY");
      }
      for (double value : {std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
        auto q=zero;q[i]=value;require(!owner.in_bounds(q),"NONFINITE_BOUNDS");
      }
    }
    std::mt19937 rng(25);std::uniform_real_distribution<double> values(-10.,10.);
    for (int i=0;i<200;++i) {
      core::Joints q;for (auto& v : q) v=values(rng);
      reference.setJointGroupPositions(group,q.data());
      require(owner.in_bounds(q)==reference.satisfiesBounds(group,0.),"RANDOM_BOUNDS_PARITY");
    }
    auto unloaded=original;unloaded.world.collision_objects.clear();unloaded.robot_state.attached_collision_objects.clear();
    acquire(owner,unloaded,"raw_pair_controls");
    std::vector<core::Joints> samples;
    for (const auto& leg : request.legs) {
      for (std::size_t i=0;i<leg.n_samples;i+=std::max<std::size_t>(1,leg.n_samples/16)) {
        core::Joints q;std::copy_n(leg.sample_positions_flat.begin()+i*6,6,q.begin());samples.push_back(q);
      }
    }
    std::ifstream witnesses(argv[4]);std::vector<core::Joints> collisions;
    while (true) {
      core::Joints q;bool complete=true;for (auto& v : q) if (!(witnesses>>v)) {complete=false;break;}
      if (!complete) break;
      collisions.push_back(q);samples.push_back(q);
    }
    require(collisions.size()>=4,"FOUR_TOOL_COLLISION_WITNESSES_REQUIRED");
    for (const auto& q : collisions) require(owner.check(q,.002,true).tool_arm_raw_minimum_m<0.,"COLLISION_WITNESS_NOT_NEGATIVE");
    for (const auto& q : samples) parity(owner,q);
    core::Joints healthy{};bool found=false;
    for (const auto& q : samples) if (owner.check(q,.002,true).valid) {healthy=q;found=true;break;}
    require(found,"HEALTHY_KNOT_REQUIRED");
    path_proof_controls(owner,healthy,collisions.front());
    const auto before=owner.check_counters();
    for (int i=0;i<20;++i) {auto q=healthy;q[5]+=i*1e-7;require(owner.check(q,.002,false).valid,"LOCAL_BOUND_VALIDITY");}
    const auto after=owner.check_counters();
    require(after.distance_bound_hits>before.distance_bound_hits,"NO_DISTANCE_REUSE");
    require(after.exact_distance_queries-before.exact_distance_queries<20,"EVERY_LOCAL_QUERY_EXACT");
    // Locate the true 2 mm boundary from an exact FCL separated/colliding pair.
    auto above=healthy,below=collisions.front();
    for (int i=0;i<48;++i) {
      core::Joints middle;for (std::size_t j=0;j<6;++j) middle[j]=(above[j]+below[j])*.5;
      if (owner.check(middle,.002,true).tool_arm_raw_minimum_m>=.002) above=middle;else below=middle;
    }
    parity(owner,above);parity(owner,below);
    require(owner.check(above,.002,true).tool_arm_raw_minimum_m>=.002,"ABOVE_MARGIN");
    require(owner.check(below,.002,true).tool_arm_raw_minimum_m<.002,"BELOW_MARGIN");
    auto changed=unloaded;changed.name="next_generation";
    const auto old_generation=owner.generation();acquire(owner,changed,"next");
    require(owner.generation()>old_generation,"GENERATION_UNCHANGED");
    owner.check(healthy,.002,false);
    require(owner.check_counters().exact_distance_queries==1 && owner.check_counters().distance_bound_hits==0,"STALE_GENERATION_KNOT");

    acquire(owner,original,"phase_base");
    core::Box box;box.id="fastpath_payload";box.pickup_object_id="fastpath_payload";
    box.world_from_pick_box=core::Pose::Identity();box.world_from_pick_box.translation()=core::Vector3(10.,11.,12.);
    core::Binding binding;binding.contact.collision_dimensions_wdh=core::Vector3(.3,.2,.15);
    binding.contact.tool_from_collision_box.translation()=core::Vector3(.01,.02,.11);
    binding.placement.container_from_box=box.world_from_pick_box;
    binding.placement.container_from_box.translation().x()+=1.;
    const auto base_message=owner.message();const auto base_identity=owner.identity();
    auto phases=core::build_phase_scenes(owner,box,binding,core::Pose::Identity());
    auto messages=phases.materialize_messages();
    for (std::size_t phase=0;phase<3;++phase) {
      auto& candidate=*phases.owners[phase];require(candidate.retained_wire_bytes()==0,"PHASE_RETAINED_SERIALIZATION");
      require(candidate.identity()!=base_identity,"PHASE_IDENTITY_REUSED");
      candidate.check(healthy,.002,false);
      require(candidate.check_counters().exact_distance_queries==1 && candidate.check_counters().distance_bound_hits==0,"STALE_PHASE_KNOT");
      // Construct the expected full-message geometry independently from the
      // simple fixture translations, never from the phase's output payload.
      auto expected=base_message;
      moveit_msgs::msg::CollisionObject expected_payload;expected_payload.id=box.id;
      expected_payload.operation=moveit_msgs::msg::CollisionObject::ADD;
      expected_payload.pose.orientation.w=1.;
      shape_msgs::msg::SolidPrimitive primitive;primitive.type=shape_msgs::msg::SolidPrimitive::BOX;
      primitive.dimensions={.3,.2,.15};expected_payload.primitives={primitive};
      geometry_msgs::msg::Pose expected_pose;expected_pose.orientation.w=1.;
      expected_pose.position.x=.01;expected_pose.position.y=.02;expected_pose.position.z=.11;
      if (phase==1) {
        expected_payload.header.frame_id="suction_contact_frame";
        expected_payload.primitive_poses={expected_pose};
        moveit_msgs::msg::AttachedCollisionObject attached;attached.link_name="suction_contact_frame";
        attached.touch_links={"suction_panel","suction_contact_frame"};attached.object=expected_payload;
        expected.robot_state.attached_collision_objects={attached};
      } else {
        expected_payload.header.frame_id="world";
        expected_pose.position.x+=phase==0?10.:11.;expected_pose.position.y+=11.;expected_pose.position.z+=12.;
        expected_payload.primitive_poses={expected_pose};expected.world.collision_objects.push_back(expected_payload);
      }
      collision_detection::AllowedCollisionMatrix expected_acm(expected.allowed_collision_matrix);
      expected_acm.setEntry(box.id,false);expected_acm.setDefaultEntry(box.id,false);
      expected_acm.setEntry(box.id,"suction_panel",true);expected_acm.setEntry(box.id,"suction_contact_frame",true);
      expected_acm.getMessage(expected.allowed_collision_matrix);
      auto rebuilt=owner.phase(expected,"full_rebuild");
      const auto expected_message=rebuilt->message();
      if (!same_attachment_geometry(messages[phase].robot_state.attached_collision_objects,
                                    expected_message.robot_state.attached_collision_objects)) {
        preserve_phase_mismatch(std::filesystem::path(argv[3]).parent_path(),phase,messages[phase],expected_message,base_message);
        throw std::runtime_error("PHASE_ATTACHMENT_GEOMETRY");
      }
      std::map<std::string,moveit_msgs::msg::CollisionObject> expected_world,actual_world;
      for (const auto& object : expected_message.world.collision_objects) expected_world.emplace(object.id,object);
      for (const auto& object : messages[phase].world.collision_objects) actual_world.emplace(object.id,object);
      if (!same_world_geometry(actual_world,expected_world)) {
        preserve_phase_mismatch(std::filesystem::path(argv[3]).parent_path(),phase,messages[phase],expected_message,base_message);
        throw std::runtime_error("PHASE_WORLD_GEOMETRY");
      }
      for (const auto& q : samples) {
        const auto a=candidate.check(q,.002,true),b=rebuilt->check(q,.002,true);
        require(a.valid==b.valid && std::abs(a.tool_arm_raw_minimum_m-b.tool_arm_raw_minimum_m)<1e-10,"PHASE_FULL_REBUILD_PARITY");
        parity(candidate,q);
      }
      collision_detection::AllowedCollisionMatrix acm(messages[phase].allowed_collision_matrix);
      collision_detection::AllowedCollision::Type permission;
      for (const auto& link : owner.model()->getLinkModelNames()) {
        const bool allowed=link=="suction_panel" || link=="suction_contact_frame";
        const bool actual=acm.getAllowedCollision(box.id,link,permission) && permission==collision_detection::AllowedCollision::ALWAYS;
        require(actual==allowed,"PAYLOAD_CONTACT_SCOPE");
      }
      require(messages[phase].robot_state.attached_collision_objects.size()==(phase==1?1:0),"PHASE_ATTACHMENT_STATE");
      std::map<std::string,moveit_msgs::msg::CollisionObject> world;
      for (const auto& object : messages[phase].world.collision_objects) world.emplace(object.id,object);
      for (const auto& object : base_message.world.collision_objects)
        require(same_object_geometry(world.at(object.id),object),"STATIC_WORLD_MUTATED");
    }
    require(owner.message()==base_message && owner.identity()==base_identity,"BASE_ALIASED_BY_PHASE");
    const auto stable=phases.owners[0]->message();messages[0].world.collision_objects.clear();
    require(phases.owners[0]->message()==stable,"MESSAGE_ALIASED");
    acquire(owner,unloaded,"base_replaced");
    require(phases.owners[0]->message()==stable,"PARENT_REPLACEMENT_MUTATED_PHASE");
    // Concurrent reads exercise the serialized per-owner scratch state.
    std::atomic<bool> concurrent_ok{true};
    auto query=[&] {for (int i=0;i<30;++i) {
      if (!owner.check(healthy,.002,false).valid) concurrent_ok=false;
      if (!owner.tool_pose(healthy).matrix().allFinite() || !owner.jacobian(healthy).allFinite()) concurrent_ok=false;
    }};
    std::thread a(query),b(query);a.join();b.join();require(concurrent_ok,"SCRATCH_CONCURRENT_QUERY");
    std::cout<<"{\"pass\":true,\"geometry_comparison_controls\":true,\"sample_count\":"<<samples.size()
             <<",\"tool_collision_witnesses\":"<<collisions.size()
             <<",\"local_bound_hits\":"<<after.distance_bound_hits-before.distance_bound_hits
             <<",\"local_exact_queries\":"<<after.exact_distance_queries-before.exact_distance_queries<<"}"<<std::endl;
    return 0;
  } catch (const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
