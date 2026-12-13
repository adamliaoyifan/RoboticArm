#include <luggage_planning/collision_policy.hpp>
#include <luggage_planning/tool_arm_acm_policy.hpp>
// Joint connections for provisional whole-operation planning. Every request owns
// a private full scene. No ApplyPlanningScene, controller or vacuum interfaces.
#include "luggage_msgs/srv/plan_snapshot_joint_path_v2.hpp"
#include "luggage_msgs/srv/plan_snapshot_joint_path_v3.hpp"
#include "luggage_planning/connection_search.hpp"
#include "luggage_planning/connection_experience.hpp"
#include <ompl/util/RandomNumbers.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/kinematic_constraints/kinematic_constraint.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <openssl/sha.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <limits>

namespace {
using Service = luggage_msgs::srv::PlanSnapshotJointPathV2;
using SessionService = luggage_msgs::srv::PlanSnapshotJointPathV3;
using Clock = std::chrono::steady_clock;
using State = moveit::core::RobotState;
const std::vector<std::string> JOINTS = {
    "elfin_joint1", "elfin_joint2", "elfin_joint3",
    "elfin_joint4", "elfin_joint5", "elfin_joint6"};

std::string sha(const unsigned char *data, size_t size) {
  unsigned char bytes[SHA256_DIGEST_LENGTH];
  SHA256(data, size, bytes);
  std::string out;
  for (auto byte : bytes) {
    out += "0123456789abcdef"[byte >> 4];
    out += "0123456789abcdef"[byte & 15];
  }
  return out;
}
std::string sha(const std::string &text) {
  return sha(reinterpret_cast<const unsigned char *>(text.data()), text.size());
}
double max_delta(const std::vector<double> &a, const std::vector<double> &b) {
  double delta = 0;
  for (size_t j = 0; j < a.size(); ++j)
    delta = std::max(delta, std::abs(a[j] - b[j]));
  return delta;
}

// Stage timing includes terminal exceptions; intervals below do not overlap.
class StageTimer {
public:
  explicit StageTimer(double &seconds) : seconds_(seconds), began_(Clock::now()) {}
  ~StageTimer() { seconds_ += std::chrono::duration<double>(Clock::now()-began_).count(); }
private:
  double &seconds_;
  Clock::time_point began_;
};

class Connector {
public:
  explicit Connector(const rclcpp::Node::SharedPtr &node)
      : node_(node), loader_(node, "robot_description", false),
        model_(loader_.getModel()) {
    if (!model_ || model_->getModelFrame() != "world")
      throw std::invalid_argument("world-frame robot model required");
    group_ = model_->getJointModelGroup("elfin_arm");
    if (!group_ || group_->getVariableNames() != JOINTS)
      throw std::invalid_argument("canonical six-joint elfin_arm required");
    std::string xml, semantic;
    node_->get_parameter("robot_description", xml);
    node_->get_parameter("robot_description_semantic", semantic);
    model_hash_ = sha(xml + semantic);
    if (!node_->has_parameter("connection_backend"))
      node_->declare_parameter<std::string>("connection_backend", "legacy");
    if (!node_->has_parameter("connection_direct_check"))
      node_->declare_parameter<bool>("connection_direct_check", true);
    seed_controlled_ = node_->has_parameter("connection_random_seed");
    if (!node_->has_parameter("connection_random_seed"))
      node_->declare_parameter<int>("connection_random_seed", 1);
    backend_ = node_->get_parameter("connection_backend").as_string();
    direct_check_ = node_->get_parameter("connection_direct_check").as_bool();
    const auto seed = node_->get_parameter("connection_random_seed").as_int();
    if ((backend_ != "legacy" && !luggage_planning::connection_backend_supported(backend_)) ||
        seed < 1 || seed > 2147483647)
      throw std::invalid_argument("unsupported connection backend or random seed");
    seed_ = static_cast<unsigned>(seed);
    // Set once before construction of any OMPL RNG. Replay launches a fresh
    // process for each seed; this is not a per-request reseeding claim.
    seed_controlled_ = seed_controlled_ || backend_ != "legacy";
    if (seed_controlled_) ompl::RNG::setSeed(seed_);
    // Fixed planner, no start-state repair adapters. A repaired endpoint would
    // sever the endpoint-branch binding of the complete operation plan.
    pipeline_ = std::make_shared<planning_pipeline::PlanningPipeline>(
        model_, node_, "ompl", "ompl_interface/OMPLPlanner", std::vector<std::string>{});
    pipeline_->displayComputedMotionPlans(false);
    pipeline_->publishReceivedRequests(false);
    pipeline_->checkSolutionPaths(true);
    if (!node_->has_parameter("joint_check_step_rad"))
      node_->declare_parameter<double>("joint_check_step_rad", .01);
    if (!node_->has_parameter("max_checked_states"))
      node_->declare_parameter<int>("max_checked_states", 50000);
    step_ = node_->get_parameter("joint_check_step_rad").as_double();
    point_limit_ = node_->get_parameter("max_checked_states").as_int();
    if (!std::isfinite(step_) || step_ <= 0 || step_ > .01 ||
        point_limit_ < 2 || point_limit_ > 50000)
      throw std::invalid_argument("invalid collision-check resolution or state cap");
    // The standalone pipeline must search at least as finely as its returned
    // path is certified. Without a group config OMPL defaults to a much larger
    // fraction of the full joint-space extent and finds paths that tunnel
    // through geometry, only to be rejected by the dense check below.
    auto manager = pipeline_->getPlannerManager();
    auto configs = manager->getPlannerConfigurations();
    const auto group_name = group_->getName();
    auto config = configs.at(group_name);
    std::ostringstream fraction;
    fraction << std::setprecision(17) << step_ / group_->getMaximumExtent();
    config.config["longest_valid_segment_fraction"] = fraction.str();
    configs[group_name] = config;
    config.name = group_name + "[RRTConnectkConfigDefault]";
    config.config["type"] = "geometric::RRTConnect";
    configs[config.name] = config;
    manager->setPlannerConfigurations(configs);
  }

  void handle_session(const SessionService::Request& req, SessionService::Response& res) {
    const auto session_started=Clock::now();
    res.session_id=req.session_id;
    res.generation=req.generation;
    res.request_id=req.request_id;
    res.snapshot_id=req.snapshot_id;
    res.model_sha256=model_hash_;
    res.scene_sha256=sha(req.scene_cdr.data(), req.scene_cdr.size());
    try {
      if (req.operation == "CLOSE") {
        experience_.close(req.session_id, req.generation);
        res.control_success=true;
        res.session_reason="SESSION_CLOSED";
      } else {
        if (req.operation != "SOLVE" || req.backend != backend_ || !seed_controlled_ ||
            req.random_seed != seed_ || req.direct_check != direct_check_ ||
            !req.deadline_monotonic_ns || req.deadline_monotonic_ns>std::numeric_limits<int64_t>::max() ||
            (req.reuse_graph && backend_ != "lazy_prm") ||
            (req.sampling_mode != "global" && req.sampling_mode != "aperture_mixture") ||
            (req.sampling_mode == "global" && !req.guide_positions_flat.empty()) ||
            (req.sampling_mode == "aperture_mixture" &&
             (backend_ == "legacy" || req.guide_positions_flat.empty())) ||
            req.guide_positions_flat.size()%6 || req.guide_positions_flat.size()>64*6 ||
            !std::isfinite(req.guide_stddev_rad) || req.guide_stddev_rad<=0 || req.guide_stddev_rad>2.)
          throw std::invalid_argument("CONNECTION_SESSION_CONFIGURATION_MISMATCH");
        const auto deadline=Clock::time_point(std::chrono::nanoseconds(req.deadline_monotonic_ns));
        if (Clock::now() >= deadline) throw std::runtime_error("SESSION_DEADLINE");
        const bool already_active=experience_.active();
        experience_.open(req.session_id, req.generation, req.max_session_bytes, req.deadline_monotonic_ns);
        if (already_active && req.reuse_graph != session_reuse_graph_)
          throw std::invalid_argument("CONNECTION_SESSION_REUSE_CONFIGURATION_CHANGED");
        session_reuse_graph_=req.reuse_graph;
        if (experience_.exhausted()) {
          res.reason="SESSION_RESOURCE_LIMIT";
          res.session_reason="SESSION_RESOURCE_LIMIT";
          res.control_success=true;
        } else {
          luggage_planning::ConnectionSampling sampling;
          sampling.guide_stddev_rad=req.guide_stddev_rad;
          for (size_t i=0; i<req.guide_positions_flat.size(); i+=6)
            sampling.guide_positions.emplace_back(req.guide_positions_flat.begin()+i,
                                                  req.guide_positions_flat.begin()+i+6);
          Service::Request query;
          query.request_id=req.request_id; query.snapshot_id=req.snapshot_id;
          query.model_sha256=req.model_sha256; query.scene_sha256=req.scene_sha256;
          query.scene_cdr=req.scene_cdr;
          query.start_joints=req.start_joints; query.goal_joints=req.goal_joints;
          query.path_constraints=req.path_constraints; query.budget_s=req.budget_s;
          rclcpp::SerializedMessage constraint_wire;
          rclcpp::Serialization<moveit_msgs::msg::Constraints> serializer;
          serializer.serialize_message(&query.path_constraints, &constraint_wire);
          // CDR alignment bytes have no message semantics and serializers may
          // leave them untouched. Size once, zero the owned buffer, then write
          // the exact fields again. Never quantize constraint coordinates.
          auto& constraint_buffer=constraint_wire.get_rcl_serialized_message();
          auto* constraint_storage=constraint_buffer.buffer;
          std::memset(constraint_storage,0,constraint_buffer.buffer_capacity);
          serializer.serialize_message(&query.path_constraints, &constraint_wire);
          const auto& bytes=constraint_wire.get_rcl_serialized_message();
          if (bytes.buffer!=constraint_storage)
            throw std::runtime_error("CONSTRAINT_SERIALIZATION_STORAGE_CHANGED");
          const auto constraint_key=sha(bytes.buffer,bytes.buffer_length);
          // Exact bytes cover map/attachment/ACM/tool through the full scene;
          // snapshot_id additionally binds the caller's immutable map identity.
          std::ostringstream key;
          key << std::quoted(query.snapshot_id) << std::quoted(query.model_sha256)
              << std::quoted(res.scene_sha256) << constraint_key
              << std::quoted(backend_) << std::setprecision(17) << step_ << ':' << point_limit_;
          const auto context=sha(key.str());
          const auto* graph=req.reuse_graph ? experience_.find(context) : nullptr;
          const auto paths_before=graph ? graph->paths.size() : 0;
          const auto context_s=std::chrono::duration<double>(Clock::now()-session_started).count();
          Service::Response result;
          handle(query, result, graph, sampling, req.reuse_graph ? context : "", deadline);
          res.request_id=result.request_id; res.snapshot_id=result.snapshot_id;
          res.model_sha256=result.model_sha256; res.scene_sha256=result.scene_sha256;
          res.complete=result.complete; res.success=result.success; res.reason=result.reason;
          res.geometric_path=std::move(result.geometric_path);
          res.checked_states=result.checked_states; res.diagnostics_json=result.diagnostics_json;
          // Constant-size provenance links each import to the chronological
          // retained-path deltas. Never copy a growing source/trace history.
          const auto* after=req.reuse_graph ? experience_.find(context) : nullptr;
          std::ostringstream extra;
          extra << ",\"session_context_s\":" << context_s
                << ",\"constraint_key\":" << std::quoted(constraint_key)
                << ",\"graph_context_key\":" << std::quoted(req.reuse_graph ? context : "")
                << ",\"context_paths_before\":" << paths_before
                << ",\"context_paths_after\":" << (after ? after->paths.size() : 0) << '}';
          res.diagnostics_json.pop_back();
          res.diagnostics_json+=extra.str();
          res.elapsed_s=result.elapsed_s;
          res.control_success=true;
          res.session_reason=experience_.exhausted() ? "SESSION_RESOURCE_LIMIT" : "SESSION_ACTIVE";
        }
      }
    } catch (const std::exception& error) {
      res.reason=res.session_reason=error.what();
    }
    res.retained_bytes=experience_.bytes();
    res.retained_paths=experience_.path_count();
    res.resource_exhausted=experience_.exhausted();
    res.elapsed_s=std::chrono::duration<double>(Clock::now()-session_started).count();
  }

  void handle(const Service::Request &req, Service::Response &res,
      const luggage_planning::ConnectionExperience* experience=nullptr,
      const luggage_planning::ConnectionSampling& sampling={},
      const std::string& retain_context="", const Clock::time_point session_deadline=Clock::time_point::max()) {
    const auto started = Clock::now();
    auto elapsed = [&]() {
      return std::chrono::duration<double>(Clock::now() - started).count();
    };
    auto expired = [&]() { return elapsed()>=req.budget_s || Clock::now()>=session_deadline; };
    res.request_id = req.request_id;
    res.snapshot_id = req.snapshot_id;
    res.model_sha256 = model_hash_;
    res.scene_sha256 = sha(req.scene_cdr.data(), req.scene_cdr.size());
    std::string last_contact;
    int planner_code = 0;
    double initialization_s = 0., endpoint_check_s = 0., pipeline_s = 0.;
    double pipeline_reported_s = 0., output_check_s = 0.;
    size_t output_vertices = 0;
    // Mutually exclusive first-rejection classification, using the same
    // contact query as validity. Never add a second collision check for logs.
    unsigned bounds_rejections=0, constraint_rejections=0;
    unsigned self_rejections=0, environment_rejections=0, unknown_collision_rejections=0;
    unsigned accepted_states=0;
    double first_geometry_s=-1., start_goal_max_delta=0., start_goal_l2_delta=0.;
    double direct_check_s = 0.;
    double experience_retention_s = 0., experience_clear_s = 0.;
    unsigned direct_checked_states = 0, search_checked_states = 0;
    bool planner_invoked = false, checking_direct = false;
    std::string direct_result = "NOT_ATTEMPTED";
    luggage_planning::JointRows checked_vertices;
    const bool graph_reuse=experience && !experience->paths.empty();
    luggage_planning::ConnectionSearchCounts sampling_counts;
    auto query_sampling=sampling;
    query_sampling.counts=&sampling_counts;
    try {
      if (req.request_id.empty() || req.snapshot_id.empty() ||
          req.model_sha256 != model_hash_ || req.scene_sha256 != res.scene_sha256 ||
          !std::isfinite(req.budget_s) || req.budget_s <= 0 || req.budget_s > 10 ||
          req.scene_cdr.empty())
        throw std::invalid_argument("identity, scene bytes or budget mismatch");
      rclcpp::SerializedMessage serialized(req.scene_cdr.size());
      auto &wire = serialized.get_rcl_serialized_message();
      std::memcpy(wire.buffer, req.scene_cdr.data(), req.scene_cdr.size());
      wire.buffer_length = req.scene_cdr.size();
      moveit_msgs::msg::PlanningScene snapshot;
      rclcpp::Serialization<moveit_msgs::msg::PlanningScene> serializer;
      serializer.deserialize_message(&serialized, &snapshot);
      if (snapshot.is_diff || snapshot.robot_state.is_diff ||
          snapshot.robot_model_name != model_->getName())
        throw std::invalid_argument("full model-matched scene required");
      auto scene = std::make_shared<planning_scene::PlanningScene>(model_);
      if (!scene->setPlanningSceneMsg(snapshot))
        throw std::invalid_argument("invalid full planning scene");
      luggage_planning::requireToolArmSelfCollisionChecked(*scene);
      kinematic_constraints::KinematicConstraintSet constraints(model_);
      if (!constraints.add(req.path_constraints, scene->getTransforms()))
        throw std::invalid_argument("invalid path constraints");
      const std::vector<double> start(req.start_joints.begin(), req.start_joints.end());
      const std::vector<double> goal(req.goal_joints.begin(), req.goal_joints.end());
      for (const auto &values : {start, goal})
        for (double value : values)
          if (!std::isfinite(value))
            throw std::invalid_argument("nonfinite joints");
      start_goal_max_delta=max_delta(start, goal);
      for (size_t joint=0; joint<start.size(); ++joint)
        start_goal_l2_delta+=(goal[joint]-start[joint])*(goal[joint]-start[joint]);
      start_goal_l2_delta=std::sqrt(start_goal_l2_delta);
      // A failed interior proposal is not an unreachable endpoint. Deadline
      // and cardinality failures still abort the whole request, without reset.
      auto check = [&](const std::vector<double> &q) -> std::string {
        if (expired())
          throw std::runtime_error("DEADLINE");
        if (res.checked_states >= static_cast<unsigned>(point_limit_))
          throw std::runtime_error("STATE_CHECK_CAP");
        ++res.checked_states;
        if (checking_direct) ++direct_checked_states;
        State state(scene->getCurrentState());
        state.setJointGroupPositions(group_, q);
        state.update();
        if (!state.satisfiesBounds(group_)) {
          ++bounds_rejections;
          return "JOINT_BOUNDS";
        }
        if (!constraints.decide(state).satisfied) {
          ++constraint_rejections;
          return "PATH_CONSTRAINT";
        }
        collision_detection::CollisionRequest query;
        query.contacts = true;
        query.max_contacts = 1;
        collision_detection::CollisionResult result;
        luggage_planning::checkCollisionWithTolerance(*scene, query, result, state);
        if (result.collision) {
          if (!result.contacts.empty())
            last_contact = result.contacts.begin()->first.first + " / " +
                           result.contacts.begin()->first.second;
          if (result.contacts.empty() || result.contacts.begin()->second.empty()) {
            ++unknown_collision_rejections;
          } else {
            const auto& contact=result.contacts.begin()->second.front();
            if (contact.body_type_1 == collision_detection::BodyTypes::WORLD_OBJECT ||
                contact.body_type_2 == collision_detection::BodyTypes::WORLD_OBJECT)
              ++environment_rejections;
            else
              ++self_rejections;  // Includes robot / attached-payload contact.
          }
          return "STATE_COLLISION";
        }
        ++accepted_states;
        return "";
      };
      auto valid = [&](const std::vector<double> &q) {
        const auto reason = check(q);
        if (!reason.empty())
          throw std::runtime_error(reason);
      };
      initialization_s = elapsed();
      {
        StageTimer timer(endpoint_check_s);
        valid(start);
        valid(goal);
      }
      checking_direct = direct_check_;
      direct_result = "DISABLED";
      if (direct_check_) {
        StageTimer timer(direct_check_s);
        const int direct_steps = std::max(1, static_cast<int>(std::ceil(max_delta(start, goal) / step_)));
        // Do not materialize an over-cap direct path or discard the request cap.
        if (direct_steps + 1 <= point_limit_ - static_cast<int>(res.checked_states)) {
          direct_result = "VALID";
          res.geometric_path.joint_names = JOINTS;
          for (int i = 0; i <= direct_steps; ++i) {
            std::vector<double> q(JOINTS.size());
            for (size_t j = 0; j < q.size(); ++j)
              q[j] = i == direct_steps ? goal[j] : start[j] + (goal[j]-start[j])*double(i)/direct_steps;
            direct_result = check(q);
            if (!direct_result.empty()) break;
            trajectory_msgs::msg::JointTrajectoryPoint point;
            point.positions = q;
            res.geometric_path.points.push_back(point);
          }
          if (direct_result.empty()) direct_result = "VALID";
        } else {
          direct_result = "DIRECT_POINT_CAP";
        }
      }
      checking_direct = false;
      if (direct_result == "VALID") first_geometry_s=elapsed();
      if (direct_result != "VALID") {
        res.geometric_path = trajectory_msgs::msg::JointTrajectory();
        std::vector<std::vector<double>> vertices;
        if (backend_ == "legacy") {
          luggage_planning::installContactTolerance(*scene);
          State start_state(scene->getCurrentState()), goal_state(start_state);
          start_state.setJointGroupPositions(group_, start);
          goal_state.setJointGroupPositions(group_, goal);
          start_state.update();
          goal_state.update();
          scene->setCurrentState(start_state);
          planning_interface::MotionPlanRequest query;
          query.group_name = group_->getName();
          query.path_constraints = req.path_constraints;
          query.planner_id = "RRTConnectkConfigDefault";
          query.num_planning_attempts = 1;
          query.allowed_planning_time = std::min(req.budget_s - elapsed(),
              std::chrono::duration<double>(session_deadline-Clock::now()).count());
          if (query.allowed_planning_time <= 0)
            throw std::runtime_error("DEADLINE");
          moveit::core::robotStateToRobotStateMsg(start_state, query.start_state);
          query.goal_constraints.push_back(
              kinematic_constraints::constructGoalConstraints(goal_state, group_, 1e-9));
          planning_interface::MotionPlanResponse result;
          planner_invoked = true;
          bool planned;
          {
            StageTimer timer(pipeline_s);
            planned = pipeline_->generatePlan(scene, query, result);
          }
          pipeline_reported_s = result.planning_time_;
          output_vertices = result.trajectory_ ? result.trajectory_->getWayPointCount() : 0;
          planner_code = result.error_code_.val;
          if (expired())
            throw std::runtime_error("DEADLINE");
          if (!planned || result.error_code_.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
              !result.trajectory_ || result.trajectory_->getWayPointCount() == 0)
            throw std::runtime_error("NO_CONNECTION");
          for (size_t i = 0; i < result.trajectory_->getWayPointCount(); ++i) {
            std::vector<double> q;
            result.trajectory_->getWayPoint(i).copyJointGroupPositions(group_, q);
            vertices.push_back(q);
          }
        } else {
          std::vector<double> lower, upper;
          for (const auto& name : JOINTS) {
            const auto& bounds = model_->getVariableBounds(name);
            if (!bounds.position_bounded_)
              throw std::invalid_argument("experimental backend requires bounded raw joints");
            lower.push_back(bounds.min_position_);
            upper.push_back(bounds.max_position_);
          }
          planner_invoked = true;
          StageTimer timer(pipeline_s);
          vertices = luggage_planning::search_connection(backend_, lower, upper, start, goal,
              step_, [&](const std::vector<double>& q) {
                const auto reason = check(q);
                ++search_checked_states;
                return reason.empty();
              },
              expired, experience, query_sampling);
          output_vertices = vertices.size();
          if (expired()) throw std::runtime_error("DEADLINE");
          if (vertices.empty()) throw std::runtime_error("NO_CONNECTION");
        }
        first_geometry_s=elapsed();
        if (max_delta(vertices.front(), start) > 1e-6 ||
            max_delta(vertices.back(), goal) > 1e-6)
          throw std::runtime_error("PLANNED_ENDPOINT_MISMATCH");
        // Exact requested endpoints are reinstated only within numerical solver
        // tolerance, then every resulting segment is checked again below.
        vertices.front() = start;
        vertices.back() = goal;
        if (vertices.size() == 1)
          vertices.push_back(goal);
        checked_vertices=vertices;
        res.geometric_path.joint_names = JOINTS;
        auto append = [&](const std::vector<double> &q) {
          valid(q);
          trajectory_msgs::msg::JointTrajectoryPoint point;
          point.positions = q;
          res.geometric_path.points.push_back(point);
        };
        StageTimer output_timer(output_check_s);
        append(start);
        for (size_t i = 1; i < vertices.size(); ++i) {
          const auto &a = vertices[i - 1];
          const auto &b = vertices[i];
          const int count = std::max(1, static_cast<int>(std::ceil(max_delta(a, b) / step_)));
          for (int k = 1; k <= count; ++k) {
            std::vector<double> q(JOINTS.size());
            for (size_t j = 0; j < q.size(); ++j)
              q[j] = k == count ? b[j] : a[j] + (b[j] - a[j]) * double(k) / count;
            append(q);
          }
        }
      }
      // The final collision call is not preemptible. Never publish a path
      // that finished after the original steady-clock allowance.
      if (expired())
        throw std::runtime_error("DEADLINE");
      if (!retain_context.empty()) {
        StageTimer retention_timer(experience_retention_s);
        if (checked_vertices.empty()) checked_vertices={start, goal};
        experience_.retain(retain_context, checked_vertices, req.request_id, expired);
        if (expired()) throw std::runtime_error("DEADLINE");
      }
      res.complete = res.success = true;
      res.reason = "CHECKED_GEOMETRIC_CONNECTION";
    } catch (const std::invalid_argument &error) {
      res.reason = std::string("INVALID_QUERY: ") + error.what();
    } catch (const std::exception &error) {
      res.reason = error.what();
      // A bounded search failure is not a proof of physical unreachability.
      res.complete = res.reason == "STATE_COLLISION" || res.reason == "JOINT_BOUNDS";
    }
    if (Clock::now()>=session_deadline) {
      StageTimer clear_timer(experience_clear_s);
      experience_.clear_graph();
    }
    if (!res.success)
      res.geometric_path = trajectory_msgs::msg::JointTrajectory();
    std::ostringstream detail;
    detail << "{\"backend\":" << std::quoted(backend_)
           << ",\"random_seed\":" << (seed_controlled_ ? std::to_string(seed_) : "null")
           << ",\"seed_scope\":" << std::quoted(seed_controlled_ ? "process" : "uncontrolled")
           << ",\"graph_reuse\":" << (graph_reuse && planner_invoked ? "true" : "false")
           << ",\"sampling_mode\":" << std::quoted(sampling.guide_positions.empty() ? "global" : "aperture_mixture")
           << ",\"guide_count\":" << sampling.guide_positions.size()
           << ",\"mixture_global_samples\":" << sampling_counts.global
           << ",\"mixture_guided_samples\":" << sampling_counts.guided
           << ",\"graph_imported_paths\":" << sampling_counts.imported_paths
           << ",\"graph_imported_edges\":" << sampling_counts.imported_edges
           << ",\"solution_reused_edges\":" << sampling_counts.solution_reused_edges
           << ",\"graph_import_s\":" << sampling_counts.import_s
           << ",\"experience_retention_s\":" << experience_retention_s
           << ",\"experience_clear_s\":" << experience_clear_s
           << ",\"search_checked_states\":"
           << (backend_ == "legacy" ? "null" : std::to_string(search_checked_states))
           << ",\"checked_states_scope\":"
           << std::quoted(backend_ == "legacy" ? "endpoints_direct_output" : "all_validity_calls")
           << ",\"joint_check_step_rad\":" << step_
           << ",\"max_checked_states\":" << point_limit_
           << ",\"initialization_s\":" << initialization_s
           << ",\"endpoint_check_s\":" << endpoint_check_s
           << ",\"direct_check_s\":" << direct_check_s
           << ",\"direct_checked_states\":" << direct_checked_states
           << ",\"direct_result\":" << std::quoted(direct_result)
           << ",\"planner_invoked\":" << (planner_invoked ? "true" : "false")
           << ",\"pipeline_s\":" << pipeline_s
           << ",\"pipeline_reported_s\":" << pipeline_reported_s
           << ",\"output_check_s\":" << output_check_s
           << ",\"output_vertices\":" << output_vertices
           << ",\"planner_code\":" << planner_code
           << ",\"first_geometry_s\":" << (first_geometry_s < 0 ? "null" : std::to_string(first_geometry_s))
           << ",\"first_geometry_boundary\":\"solver_return_before_dense_output_check\""
           << ",\"start_goal_max_delta_rad\":" << start_goal_max_delta
           << ",\"start_goal_l2_delta_rad\":" << start_goal_l2_delta
           << ",\"rejection_order\":\"bounds,constraints,collision\""
           << ",\"bounds_rejections\":" << bounds_rejections
           << ",\"constraint_rejections\":" << constraint_rejections
           << ",\"self_collision_rejections\":" << self_rejections
           << ",\"environment_collision_rejections\":" << environment_rejections
           << ",\"unclassified_collision_rejections\":" << unknown_collision_rejections
           << ",\"accepted_states\":" << accepted_states
           << ",\"terminal_reason\":" << std::quoted(res.reason)
           << ",\"last_contact\":" << std::quoted(last_contact) << "}";
    res.diagnostics_json = detail.str();
    res.elapsed_s = elapsed();
  }

private:
  bool session_reuse_graph_ = false;
  rclcpp::Node::SharedPtr node_;
  robot_model_loader::RobotModelLoader loader_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup *group_;
  planning_pipeline::PlanningPipelinePtr pipeline_;
  std::string model_hash_;
  std::string backend_;
  bool direct_check_, seed_controlled_;
  unsigned seed_;
  double step_;
  int point_limit_;
  luggage_planning::ConnectionExperienceSession experience_;
};
} // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "snapshot_joint_path", rclcpp::NodeOptions()
          .automatically_declare_parameters_from_overrides(true));
  Connector connector(node);
  auto service = node->create_service<Service>(
      "/joint_operation/plan_connection",
      [&](Service::Request::SharedPtr req, Service::Response::SharedPtr res) {
        connector.handle(*req, *res);
      });
  auto session_service = node->create_service<SessionService>(
      "/joint_operation/plan_connection_v3",
      [&](SessionService::Request::SharedPtr req, SessionService::Response::SharedPtr res) {
        connector.handle_session(*req, *res);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
