#include <luggage_planning/collision_policy.hpp>
// Exact-target IK on one caller-owned full scene. No live-scene mutation.
#pragma once
#include "luggage_msgs/srv/refine_snapshot_tool_target_v2.hpp"
#include "luggage_planning/pickup_departure.hpp"
#include "luggage_planning/snapshot_scene_cache.hpp"
#include <geometric_shapes/shapes.h>
#include <memory>
#include <mutex>
#include <moveit/planning_scene/planning_scene.h>
#include <openssl/sha.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <vector>

namespace luggage_planning {
using SnapshotIKService = luggage_msgs::srv::RefineSnapshotToolTargetV2;

// Select a solver proposal, never rewrite an issued path or clamp a joint.
// KDL may return a revolute equivalent a full turn away from its input seed.
// Choose only exact 2*pi equivalents inside the actual loaded joint bounds.
inline bool selectNearestIKWinding(moveit::core::RobotState& state,
    const moveit::core::JointModelGroup* group, const std::vector<double>& reference) {
  const auto& names = group->getVariableNames();
  if (reference.size()!=names.size()) return false;
  for (size_t i=0;i<names.size();++i) {
    if (state.getRobotModel()->getJointOfVariable(names[i])->getType()!=moveit::core::JointModel::REVOLUTE)
      continue;
    const double q=state.getVariablePosition(names[i]);
    if (!std::isfinite(q) || !std::isfinite(reference[i])) return false;
    const double turn=2*M_PI;
    double k=std::round((reference[i]-q)/turn);
    const auto& bounds=state.getRobotModel()->getVariableBounds(names[i]);
    if (bounds.position_bounded_) {
      const double lower=std::ceil((bounds.min_position_-q)/turn);
      const double upper=std::floor((bounds.max_position_-q)/turn);
      if (lower>upper) return false;
      k=std::max(lower,std::min(upper,k));
    }
    state.setVariablePosition(names[i],q+k*turn);
  }
  state.update();
  return true;
}

class SnapshotToolIK {
 public:
  SnapshotToolIK(moveit::core::RobotModelConstPtr model, std::string hash)
      : model_(std::move(model)), model_hash_(std::move(hash)), scene_cache_(model_, model_hash_) {}

  void handle(const SnapshotIKService::Request& req, SnapshotIKService::Response& res) const {
    const auto began = std::chrono::steady_clock::now();
    // Guard the scene's collision backend and the model's KDL solver together.
    // Waiting remains charged to the caller's existing steady-clock budget.
    std::lock_guard<std::mutex> query_lock(query_mutex_);
    auto elapsed = [&]() {return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();};
    // Diagnostics only: a scene may consume the query budget before IK starts.
    // Keep these phases distinct from solver/collision feasibility evidence.
    double initialization_s=0;
    double seed_prepare_s=0, ik_s=0, final_validation_s=0;
    SnapshotSceneCache::Preparation preparation;
    std::string stage="initialization";
    res.request_id=req.request_id;res.snapshot_id=req.snapshot_id;res.model_sha256=model_hash_;
    unsigned char bytes[SHA256_DIGEST_LENGTH];
    SHA256(req.scene_cdr.data(),req.scene_cdr.size(),bytes);
    for (auto byte:bytes) {
      res.scene_sha256 += "0123456789abcdef"[byte>>4];
      res.scene_sha256 += "0123456789abcdef"[byte&15];
    }
    std::string contact;
    try {
      const auto* group=model_->getJointModelGroup("elfin_arm");
      const auto* tcp=model_->getLinkModel("suction_contact_frame");
      const std::vector<std::string> joints={"elfin_joint1","elfin_joint2","elfin_joint3",
          "elfin_joint4","elfin_joint5","elfin_joint6"};
      if (!group || !tcp || !group->getSolverInstance() || model_->getModelFrame()!="world"
          || group->getVariableNames()!=joints)
        throw std::invalid_argument("world-rooted canonical six-joint IK model required");
      if (req.request_id.empty() || req.snapshot_id.empty() || req.model_sha256!=model_hash_
          || req.scene_sha256!=res.scene_sha256 || req.scene_cdr.empty()
          || req.scene_cdr.size()>64*1024*1024 || !std::isfinite(req.budget_s)
          || req.budget_s<=0 || req.budget_s>10)
        throw std::invalid_argument("identity, scene bytes or budget mismatch");
      for (double q:req.seed_joints) if (!std::isfinite(q)) throw std::invalid_argument("nonfinite seed");
      initialization_s=elapsed();
      stage="scene_decode";
      const auto& prepared=scene_cache_.acquire(req.scene_cdr,req.model_sha256,preparation);
      const auto& snapshot=prepared.message;
      const planning_scene::PlanningScene& scene=*prepared.scene;
      stage="seed_prepare";
      auto phase_began=elapsed();
      moveit::core::RobotState state(scene.getCurrentState());
      state.setJointGroupPositions(group,req.seed_joints.data());state.update();
      if (!state.satisfiesBounds(group)) throw std::invalid_argument("seed outside joint bounds");
      const auto& p=req.world_from_tool;
      Eigen::Quaterniond orientation(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
      Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
      target.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);
      if (!orientation.coeffs().allFinite() || std::abs(orientation.squaredNorm()-1)>1e-6
          || !target.matrix().allFinite()) throw std::invalid_argument("invalid target pose");
      target.linear()=orientation.toRotationMatrix();
      std::unique_ptr<PickupDeparture> departure;
      if (!req.pickup_departure.support_object_id.empty()) {
        const auto* body=scene.getCurrentState().getAttachedBody(req.support_payload_id);
        if (!body || body->getAttachedLinkName()!="suction_contact_frame" ||
            body->getShapes().size()!=1 || body->getShapes()[0]->type!=shapes::BOX ||
            body->getShapePoses().size()!=1)
          throw std::invalid_argument("PICKUP_SUPPORT_ATTACHED_BOX_REQUIRED");
        const auto* shape=static_cast<const shapes::Box*>(body->getShapes()[0].get());
        std::array<double,3> dimensions{shape->size[0],shape->size[1],shape->size[2]};
        departure=std::make_unique<PickupDeparture>(req.pickup_departure,snapshot,dimensions,
            body->getPose()*body->getShapePoses()[0]);
      } else if (!req.support_payload_id.empty()) {
        throw std::invalid_argument("PICKUP_SUPPORT_DESCRIPTOR_REQUIRED");
      }
      seed_prepare_s=elapsed()-phase_began;
      auto valid=[&](moveit::core::RobotState& sample) {
        if (elapsed()>=req.budget_s || ++res.checked_states>1000 || !sample.satisfiesBounds(group)) return false;
        sample.update();
        collision_detection::CollisionRequest query;query.contacts=true;query.max_contacts=1;
        auto acm=scene.getAllowedCollisionMatrix();
        if (departure) {
          const auto& tool=sample.getGlobalLinkTransform(tcp);
          if (!departure->permits(tool)) return false;
          if (departure->overlap(tool))
            acm.setEntry(req.support_payload_id,departure->support_id(),true);
        }
        collision_detection::CollisionResult result;checkCollisionWithTolerance(scene,query,result,sample,acm);
        if (!result.contacts.empty()) contact=result.contacts.begin()->first.first+" / "+result.contacts.begin()->first.second;
        return !result.collision;
      };
      bool solved=false;
      const std::vector<double> seed(req.seed_joints.begin(),req.seed_joints.end());
      stage="ik";
      phase_began=elapsed();
      if (elapsed()<req.budget_s) {
        auto callback=[&](moveit::core::RobotState* sample,const moveit::core::JointModelGroup* g,const double* values) {
          sample->setJointGroupPositions(g,values);
          return selectNearestIKWinding(*sample,g,seed) && valid(*sample);
        };
        solved=state.setFromIK(group,target,tcp->getName(),std::min(.05,req.budget_s-elapsed()),callback);
      }
      ik_s=elapsed()-phase_began;
      stage="final_validation";
      phase_began=elapsed();
      solved=solved && selectNearestIKWinding(state,group,seed);
      state.update();
      const auto actual=state.getGlobalLinkTransform(tcp);
      solved=solved && (actual.translation()-target.translation()).norm()<1e-4
          && Eigen::Quaterniond(actual.linear()).angularDistance(orientation)<1e-3 && valid(state);
      res.complete=elapsed()<req.budget_s && res.checked_states<=1000;
      res.success=res.complete && solved;
      res.reason=res.success?"EXACT_TARGET_CHECKED":res.complete?"NO_VALID_IK":"DEADLINE_OR_CHECK_CAP";
      if (res.success) {
        std::vector<double> values;state.copyJointGroupPositions(group,values);
        std::copy(values.begin(),values.end(),res.joints.begin());
      }
      final_validation_s=elapsed()-phase_began;
    } catch (const std::exception& error) {
      if (stage=="scene_decode") stage=preparation.stage;
      res.complete=false;res.success=false;res.reason=std::string("INVALID_QUERY: ")+error.what();
    }
    res.elapsed_s=elapsed();
    if (!res.success) std::fill(res.joints.begin(),res.joints.end(),0.);
    std::ostringstream diagnostic;
    diagnostic<<std::setprecision(12)<<"{\"last_contact\":"<<std::quoted(contact)
        <<",\"terminal_stage\":"<<std::quoted(stage)
        <<",\"scene_cache\":{\"hit\":"<<(preparation.hit?"true":"false")
        <<",\"retained_scenes\":"<<scene_cache_.retainedScenes()
        <<",\"retained_cdr_bytes\":"<<scene_cache_.retainedWireBytes()<<"}"
        <<",\"timings_s\":{\"initialization\":"<<initialization_s
        <<",\"scene_lookup\":"<<preparation.lookup_s
        <<",\"scene_decode\":"<<preparation.decode_s<<",\"scene_build\":"<<preparation.build_s
        <<",\"seed_prepare\":"<<seed_prepare_s<<",\"ik\":"<<ik_s
        <<",\"final_validation\":"<<final_validation_s<<"}}";
    res.diagnostics_json=diagnostic.str();
  }
 private:
  moveit::core::RobotModelConstPtr model_;
  std::string model_hash_;
  mutable std::mutex query_mutex_;
  mutable SnapshotSceneCache scene_cache_;
};
} // namespace luggage_planning
