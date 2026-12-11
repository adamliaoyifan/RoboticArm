#include <luggage_planning/collision_policy.hpp>
#include <luggage_planning/tool_arm_acm_policy.hpp>
#pragma once
// Bounded multi-seed local reachability. Owns private scenes, never publishes
// or applies them. Output is untimed geometric evidence, not execution
// authority.
#include "luggage_msgs/srv/check_grasp_local_paths.hpp"
#include "luggage_planning/snapshot_tool_ik.hpp"
#include "luggage_planning/pickup_departure.hpp"
#include <algorithm>
#include <chrono>
#include <geometric_shapes/shapes.h>
#include <iomanip>
#include <map>
#include <set>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <openssl/sha.h>
#include <rclcpp/rclcpp.hpp>
#include <sstream>

#include <functional>

namespace luggage_planning::operation_local {
using Service = luggage_msgs::srv::CheckGraspLocalPaths;
using State = moveit::core::RobotState;
using Clock = std::chrono::steady_clock;
inline Eigen::Isometry3d pose(const geometry_msgs::msg::Pose &p) {
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y,
                       p.orientation.z);
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  if (!q.coeffs().allFinite() || std::abs(q.squaredNorm() - 1) > 1e-6 ||
      !t.matrix().allFinite())
    throw std::invalid_argument("invalid pose");
  t.linear() = q.toRotationMatrix();
  return t;
}
inline std::string sha(const std::string &s) {
  unsigned char bytes[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(s.data()), s.size(), bytes);
  std::string out;
  for (auto b : bytes) {
    out += "0123456789abcdef"[b >> 4];
    out += "0123456789abcdef"[b & 15];
  }
  return out;
}
class Checker {
public:
  using Elapsed = std::function<double()>;
  using SeedCompleted = std::function<void(unsigned, size_t)>;
  Checker(moveit::core::RobotModelConstPtr model, const Service::Request &req,
          Elapsed elapsed_source = {}, SeedCompleted seed_completed = {})
      : model_(model), scene_(model), req_(req), started_(Clock::now()),
        elapsed_override_(std::move(elapsed_source)), seed_completed_(std::move(seed_completed)) {
    if (model_->getModelFrame() != "world")
      throw std::invalid_argument("world model frame required");
    group_ = model_->getJointModelGroup("elfin_arm");
    tcp_ = model_->getLinkModel("suction_contact_frame");
    if (!group_ || !tcp_ || !group_->getSolverInstance())
      throw std::runtime_error("IK_SOLVER_UNAVAILABLE");
    const std::vector<std::string> canonical{
        "elfin_joint1", "elfin_joint2", "elfin_joint3",
        "elfin_joint4", "elfin_joint5", "elfin_joint6"};
    if (group_->getVariableNames() != canonical)
      throw std::invalid_argument("canonical six-joint group required");
    for (const auto *hints : {&req.pick_entry_seed_joints_flat,
                              &req.place_entry_seed_joints_flat}) {
      if (hints->size() % 6 || hints->size() > 18 ||
          !std::all_of(hints->begin(), hints->end(),
                       [](double value) { return std::isfinite(value); }))
        throw std::invalid_argument("at most three finite entry seed rows required");
    }
    if (req.scene.is_diff || !scene_.setPlanningSceneMsg(req.scene))
      throw std::invalid_argument("full scene required");
    luggage_planning::requireToolArmSelfCollisionChecked(scene_);
    if (scene_.getWorld()->hasObject(payload_) ||
        !req.scene.robot_state.attached_collision_objects.empty())
      throw std::invalid_argument(
          "payload identity conflict or existing attachment");
    for (double d : req.box_wdh)
      if (!std::isfinite(d) || d <= 0)
        throw std::invalid_argument("invalid dimensions");
    g_ = pose(req.box_from_tcp);
    shape_ = std::make_shared<shapes::Box>(req.box_wdh[0], req.box_wdh[1],
                                           req.box_wdh[2]);
    if (!req.pickup_departure.support_object_id.empty()) {
      departure_ = std::make_unique<luggage_planning::PickupDeparture>(
          req.pickup_departure, req.scene, req.box_wdh, g_.inverse());
      const auto start = luggage_planning::PickupDeparture::transform(
          req.pickup_departure.world_from_start_tool);
      const auto finish = luggage_planning::PickupDeparture::transform(
          req.pickup_departure.world_from_finish_tool);
      if ((start.matrix()-(pose(req.pick_box_world)*g_).matrix()).norm()>1e-7 ||
          (finish.matrix()-pose(req.pick_lift_world).matrix()).norm()>1e-7)
        throw std::invalid_argument("PICKUP_SUPPORT_LOCAL_TARGET_MISMATCH");
    }
    // Same cup-only contact permission as production pickup. No sensor, arm,
    // floor, cargo or container contacts are exempted.
    scene_.getAllowedCollisionMatrixNonConst().setEntry(payload_,
                                                        "suction_panel", true);
    initialization_s_ = elapsed();
  }
  bool expired() const { return elapsed() >= req_.budget_s; }
  double elapsed() const {
    return elapsed_override_ ? elapsed_override_() :
        std::chrono::duration<double>(Clock::now() - started_).count();
  }
  void run(Service::Response &res) {
    auto began = Clock::now();
    search(pose(req_.pick_box_world), pose(req_.pick_approach_world),
           pose(req_.pick_lift_world), false, res.pick_branches);
    const double pick_s = secondsSince(began);
    began = Clock::now();
    if (!expired())
      search(pose(req_.place_box_world), pose(req_.place_entry_world),
             pose(req_.place_retreat_world), true, res.place_branches);
    const double place_s = secondsSince(began);
    res.complete = !expired();
    res.reason = expired()                    ? "DEADLINE"
                 : res.pick_branches.empty()  ? "NO_PICK_LOCAL_BRANCH"
                 : res.place_branches.empty() ? "NO_PLACE_LOCAL_BRANCH"
                                              : "LOCAL_PATHS_VALID";
    if (expired()) {
      res.pick_branches.clear();
      res.place_branches.clear();
    }
    std::ostringstream out;
    out << "{\"ik_attempts\":" << ik_ << ",\"collision_checks\":" << checks_
        << ",\"collision_rejections\":" << collisions_
        << ",\"joint_jump_rejections\":" << jumps_
        << ",\"seed_limit\":8,\"branches_per_end\":2,\"translation_step_m\":0."
           "005,\"joint_step_rad\":0.01}";
    auto diagnostic = out.str();
    diagnostic.pop_back();
    std::ostringstream detail;
    // IK's validity callback contains collision checking: these two timers
    // overlap and must never be summed as exclusive stage costs.
    detail << diagnostic << ",\"initialization_s\":" << initialization_s_
           << ",\"pick_search_s\":" << pick_s
           << ",\"place_search_s\":" << place_s
           << ",\"ik_inclusive_s\":" << ik_s_
           << ",\"collision_s\":" << collision_s_
           << ",\"last_contact\":" << std::quoted(last_contact_)
           << ",\"pickup_support_rejections\":" << support_rejections_
           << ",\"last_pickup_support_reason\":" << std::quoted(last_support_reason_)
           << ",\"pick_hint_count\":" << req_.pick_entry_seed_joints_flat.size() / 6
           << ",\"place_hint_count\":" << req_.place_entry_seed_joints_flat.size() / 6
           << ",\"collision_samples\":[";
    for (size_t i=0;i<contact_samples_.size();++i) {
      if (i) detail << ',';
      detail << contact_samples_[i];
    }
    detail << "],\"phase_counts\":{";
    bool first_phase=true;
    for (const auto& item : phase_counts_) {
      if (!first_phase) detail << ',';
      first_phase=false;
      detail << std::quoted(item.first) << ":" << item.second;
    }
    detail << "}" << ",\"seed_outcomes\":[";
    for (size_t i=0;i<seed_outcomes_.size();++i) {
      if (i) detail << ',';
      detail << std::quoted(seed_outcomes_[i]);
    }
    detail << "]}";
    res.diagnostics_json = detail.str();
  }

  // Each emitted branch already has both paths checked. Completion describes
  // seed coverage only; a later deadline never revokes earlier witnesses.
  void runPhase(bool place, const std::vector<uint32_t>& seeds, unsigned limit,
                std::vector<luggage_msgs::msg::GraspLocalBranch>& branches,
                std::vector<uint32_t>& processed) {
    search(pose(place ? req_.place_box_world : req_.pick_box_world),
           pose(place ? req_.place_entry_world : req_.pick_approach_world),
           pose(place ? req_.place_retreat_world : req_.pick_lift_world), place,
           branches, seeds, limit, false, &processed);
  }

private:
  static double secondsSince(Clock::time_point began) {
    return std::chrono::duration<double>(Clock::now() - began).count();
  }
  void payload(State &state, const Eigen::Isometry3d &box, bool carrying) {
    state.clearAttachedBodies();
    scene_.getWorldNonConst()->removeObject(payload_);
    if (carrying) {
      std::vector<shapes::ShapeConstPtr> shapes{shape_};
      EigenSTL::vector_Isometry3d origins{Eigen::Isometry3d::Identity()};
      state.attachBody(payload_, g_.inverse(), shapes, origins,
                       std::set<std::string>{"suction_panel"}, tcp_->getName());
    } else
      scene_.getWorldNonConst()->addToObject(payload_, shape_, box);
    state.update();
  }
  bool valid(State &state) {
    if (expired() || !state.satisfiesBounds(group_)) {
      ++phase_counts_[phase_+".expired_or_bounds"];
      return false;
    }
    state.update();
    ++checks_;
    ++phase_counts_[phase_+".checks"];
    auto acm = scene_.getAllowedCollisionMatrix();
    if (phase_=="pick_departure" && departure_) {
      const auto& tool=state.getGlobalLinkTransform(tcp_);
      if (!departure_->permits(tool)) {
        ++support_rejections_;last_support_reason_="NOMINAL_CLEARANCE_OR_FOOTPRINT";
        return false;
      }
      if (departure_->overlap(tool)) acm.setEntry(payload_, departure_->support_id(),true);
    }
    collision_detection::CollisionRequest q;
    q.contacts = true;
    q.max_contacts = 1;
    collision_detection::CollisionResult r;
    const auto collision_began = Clock::now();
    checkCollisionWithTolerance(scene_, q, r, state, acm);
    collision_s_ += secondsSince(collision_began);
    if (r.collision) {
      ++collisions_;
      ++phase_counts_[phase_+".collision_rejections"];
      if (!r.contacts.empty())
        last_contact_ = r.contacts.begin()->first.first + " / " +
                        r.contacts.begin()->first.second;
      if (!r.contacts.empty() && !r.contacts.begin()->second.empty() &&
          phase_sample_counts_[phase_]<12 &&
          sampled_contacts_.insert(phase_+":"+last_contact_).second) {
        ++phase_sample_counts_[phase_];
        const auto &contact=r.contacts.begin()->second.front();
        std::vector<double> joints;
        state.copyJointGroupPositions(group_,joints);
        const auto tcp=state.getGlobalLinkTransform(tcp_).translation();
        std::ostringstream sample;
        sample << "{\"phase\":" << std::quoted(phase_)
               << ",\"pair\":" << std::quoted(last_contact_)
               << ",\"depth_m\":" << contact.depth
               << ",\"contact_world\":[" << contact.pos.x() << ',' << contact.pos.y() << ',' << contact.pos.z()
               << "],\"tcp_world\":[" << tcp.x() << ',' << tcp.y() << ',' << tcp.z() << "],\"joints\":[";
        for (size_t i=0;i<joints.size();++i) {if(i)sample << ',';sample << joints[i];}
        sample << "]}";
        contact_samples_.push_back(sample.str());
      }
    }
    return !r.collision;
  }
  bool solve(State &state, const Eigen::Isometry3d &target) {
    if (expired())
      return false;
    ++ik_;
    ++phase_counts_[phase_+".ik_attempts"];
    std::vector<double> reference;
    state.copyJointGroupPositions(group_,reference);
    auto cb = [this,&reference](State *s, const moveit::core::JointModelGroup *g,
                     const double *values) {
      s->setJointGroupPositions(g, values);
      return luggage_planning::selectNearestIKWinding(*s,g,reference) && valid(*s);
    };
    const auto ik_began = Clock::now();
    const bool solved = state.setFromIK(group_, target, tcp_->getName(),
                         std::min(.05, req_.budget_s - elapsed()), cb);
    ik_s_ += secondsSince(ik_began);
    if (!solved) {
      ++phase_counts_[phase_+".ik_failed"];
      return false;
    }
    if (!luggage_planning::selectNearestIKWinding(state,group_,reference)) return false;
    state.update();
    auto actual = state.getGlobalLinkTransform(tcp_);
    return !expired() &&
           (actual.translation() - target.translation()).norm() < 1e-4 &&
           Eigen::Quaterniond(actual.linear())
                   .angularDistance(Eigen::Quaterniond(target.linear())) <
               1e-3 &&
           valid(state);
  }
  void append(trajectory_msgs::msg::JointTrajectory &path, const State &state) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    state.copyJointGroupPositions(group_, point.positions);
    path.points.push_back(point);
  }
  bool path(State &state, const Eigen::Isometry3d &target,
            trajectory_msgs::msg::JointTrajectory &result) {
    result.joint_names = group_->getVariableNames();
    append(result, state);
    const auto start = state.getGlobalLinkTransform(tcp_);
    Eigen::Quaterniond qa(start.linear()), qb(target.linear());
    const int count = std::max(
        1, static_cast<int>(std::ceil(std::max(
               (start.translation() - target.translation()).norm() / .005,
               qa.angularDistance(qb) / .03))));
    if (count > 400)
      return false;
    for (int i = 1; i <= count; ++i) {
      double f = double(i) / count;
      Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
      goal.translation() =
          (1 - f) * start.translation() + f * target.translation();
      goal.linear() = qa.slerp(f, qb).toRotationMatrix();
      State previous(state);
      if (!solve(state, goal))
        return false;
      std::vector<double> a, b;
      previous.copyJointGroupPositions(group_, a);
      state.copyJointGroupPositions(group_, b);
      double delta = 0;
      for (size_t j = 0; j < a.size(); ++j)
        delta = std::max(delta, std::abs(a[j] - b[j]));
      if (delta > .15) {
        ++jumps_;
        ++phase_counts_[phase_+".joint_jump"];
        return false;
      }
      int steps = std::max(1, static_cast<int>(std::ceil(delta / .01)));
      for (int k = 1; k <= steps; ++k) {
        State sample(previous);
        // Keep the IK endpoint itself at the join. Interpolating at f=1 can
        // introduce rounding, severing the exact incoming/outgoing q binding.
        if (k == steps)
          sample = state;
        else
          previous.interpolate(state, double(k) / steps, sample);
        if (!valid(sample))
          return false;
        append(result, sample);
      }
    }
    return !expired();
  }
  void search(const Eigen::Isometry3d &box, const Eigen::Isometry3d &entry,
              const Eigen::Isometry3d &exit, bool incoming_carrying,
              std::vector<luggage_msgs::msg::GraspLocalBranch> &branches,
              const std::vector<uint32_t>& seeds = {0,1,2,3,4,5,6,7},
              unsigned branch_limit = 2, bool legacy_near_dedup = true,
              std::vector<uint32_t>* processed = nullptr) {
    const auto contact = box * g_;
    const auto &hints = incoming_carrying ? req_.place_entry_seed_joints_flat
                                        : req_.pick_entry_seed_joints_flat;
    const unsigned hint_count = static_cast<unsigned>(hints.size() / 6);
    for (unsigned seed : seeds) {
      if (branches.size() >= branch_limit || expired()) break;
      // On every exit from a seed (including rejection), publish progress only
      // if it completed before expiry. An interrupted seed remains retryable.
      const auto prior_branches = branches.size();
      struct Progress {
        std::function<void()> finish;
        ~Progress() { finish(); }
      } progress{[&, seed]() {
        if (!expired() || branches.size() > prior_branches) {
          if (processed) processed->push_back(seed);
          if (seed_completed_) seed_completed_(seed, branches.size());
        }
      }};
      State state(scene_.getCurrentState());
      payload(state, box, incoming_carrying);
      if (seed < hint_count) {
        const auto begin = hints.begin() + seed * 6;
        const std::vector<double> q(begin, begin + 6);
        state.setJointGroupPositions(group_, q);
        state.update();
        if (!state.satisfiesBounds(group_))
          continue;
      } else if (seed > hint_count) {
        std::vector<double> q;
        state.copyJointGroupPositions(group_, q);
        for (size_t j = 0; j < q.size(); ++j) {
          const auto &b =
              model_->getVariableBounds(group_->getVariableNames()[j]);
          const double low = b.position_bounded_ ? b.min_position_ : -M_PI,
                       high = b.position_bounded_ ? b.max_position_ : M_PI;
          q[j] = low + (high - low) * std::fmod(.5 + (seed - hint_count) * .61803398875 +
                                                    j * .41421356237,
                                                1.0);
        }
        state.setJointGroupPositions(group_, q);
        state.update();
      }
      phase_=incoming_carrying ? "place_entry" : "pick_entry";
      if (!solve(state, entry)) {
        seed_outcomes_.push_back(phase_+":"+std::to_string(seed)+":IK_FAILED");
        continue;
      }
      luggage_msgs::msg::GraspLocalBranch branch;
      branch.seed_index = seed;
      phase_=incoming_carrying ? "place_contact" : "pick_contact";
      if (!path(state, contact, branch.incoming)) {
        seed_outcomes_.push_back(phase_+":"+std::to_string(seed)+":PATH_FAILED");
        continue;
      }
      payload(state, box, !incoming_carrying);
      phase_=incoming_carrying ? "place_departure" : "pick_departure";
      if (!valid(state) || !path(state, exit, branch.outgoing)) {
        seed_outcomes_.push_back(phase_+":"+std::to_string(seed)+":PATH_FAILED");
        continue;
      }
      if (!incoming_carrying && departure_) {
        auto ordered = *departure_;
        bool supported = true;
        for (const auto& point : branch.outgoing.points) {
          state.setJointGroupPositions(group_, point.positions);
          state.update();
          if (!ordered.observe(state.getGlobalLinkTransform(tcp_))) {
            supported=false;break;
          }
        }
        if (!supported || !ordered.finished()) {
          ++support_rejections_;last_support_reason_="ORDERED_DEPARTURE_OR_FINAL_CLEARANCE";
          continue;
        }
      }
      if (expired()) break;
      bool duplicate = false;
      // Legacy consumers retain their original diversity heuristic. V1 keeps
      // every fully verified seed result, including close contacts and winding;
      // exact path sharing/provenance is handled by the request result store.
      if (legacy_near_dedup) for (const auto &b : branches) {
        double d = 0;
        const auto &x = b.incoming.points.back().positions;
        const auto &y = branch.incoming.points.back().positions;
        for (size_t j = 0; j < x.size(); ++j)
          d = std::max(d, std::abs(x[j] - y[j]));
        if (d < .05)
          duplicate = true;
      }
      if (!duplicate)
        branches.push_back(branch);
    }
  }
  moveit::core::RobotModelConstPtr model_;
  planning_scene::PlanningScene scene_;
  const Service::Request &req_;
  Clock::time_point started_;
  Elapsed elapsed_override_;
  SeedCompleted seed_completed_;
  const moveit::core::JointModelGroup *group_;
  const moveit::core::LinkModel *tcp_;
  Eigen::Isometry3d g_;
  shapes::ShapeConstPtr shape_;
  std::unique_ptr<luggage_planning::PickupDeparture> departure_;
  const std::string payload_ = "prior-local-box";
  std::string last_contact_;
  std::string phase_;
  std::map<std::string,unsigned> phase_counts_;
  std::map<std::string,unsigned> phase_sample_counts_;
  std::vector<std::string> seed_outcomes_;
  std::string last_support_reason_;
  std::set<std::string> sampled_contacts_;
  std::vector<std::string> contact_samples_;
  unsigned ik_ = 0, checks_ = 0, collisions_ = 0, jumps_ = 0;
  unsigned support_rejections_ = 0;
  double initialization_s_ = 0, ik_s_ = 0, collision_s_ = 0;
};
} // namespace luggage_planning::operation_local
