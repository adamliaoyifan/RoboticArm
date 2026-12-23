#include "motion_socket.hpp"
#include "luggage_decision_core/json_adapter.hpp"
#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/motion.hpp"
#include "luggage_decision_core/route.hpp"
#include "luggage_decision_core/phase_scenes.hpp"
#include "luggage_decision_core/joint_planner.hpp"
#include "luggage_decision_core/certification_adapter.hpp"
#include "luggage_decision_core/runtime_limits.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <sstream>
#include <string_view>

namespace core=luggage_decision_core;
namespace {
Json::Value write_check_stage(const core::CheckBreakdown::Stage& stage) {
  Json::Value row;
  row["checks"]=Json::UInt64(stage.checks);
  row["bounds_rejects"]=Json::UInt64(stage.bounds_rejects);
  row["boolean_queries"]=Json::UInt64(stage.boolean_queries);
  row["distance_queries"]=Json::UInt64(stage.distance_queries);
  row["proof_attempts"]=Json::UInt64(stage.proof_attempts);
  row["distance_bound_hits"]=Json::UInt64(stage.distance_bound_hits);
  row["exact_distance_queries"]=Json::UInt64(stage.exact_distance_queries);
  row["tolerant_queries"]=Json::UInt64(stage.tolerant_queries);
  row["check_wall_s"]=stage.check_wall_s;
  row["bounds_s"]=stage.bounds_s;
  row["boolean_s"]=stage.boolean_s;
  row["proof_s"]=stage.proof_s;
  row["distance_self_s"]=stage.distance_self_s;
  row["tolerant_s"]=stage.tolerant_s;
  row["residual_s"]=stage.check_wall_s-stage.bounds_s-stage.boolean_s-stage.proof_s
      -stage.distance_self_s-stage.tolerant_s;
  row["exact_check_s"]=stage.exact_check_s;
  return row;
}

Json::Value write_placements(const core::PlacementCounts& counts) {
  Json::Value result;
  result["unique_xy"]=Json::UInt64(counts.xy.size());
  result["by_layer_yaw"]=Json::arrayValue;
  std::size_t poses=0;
  for(const auto& [key,points] : counts.by_layer_yaw) {
    Json::Value row;
    row["bottom_z_container"]=key.first;
    row["directed_yaw_deg"]=key.second;
    row["unique_xy"]=Json::UInt64(points.size());
    result["by_layer_yaw"].append(row);
    poses+=points.size();
  }
  result["directed_poses"]=Json::UInt64(poses);
  return result;
}

Json::Value write_search(const core::SearchDiagnostics& search) {
  Json::Value result;
  auto& placements=result["placements"];
  placements["lookahead_expanded"]=Json::UInt64(search.lookahead_expanded);
  placements["generated"]=write_placements(search.generated);
  placements["admitted"]=write_placements(search.admitted);
  placements["visited"]=write_placements(search.visited);
  placements["selected"]=write_placements(search.selected);
  result["bindings"]=Json::arrayValue;
  for(const auto& [key,jobs] : search.jobs) {
    Json::Value row;
    row["contact_rank"]=Json::UInt64(key.first);
    row["gap_slot"]=Json::UInt64(key.second);
    row["available"]=Json::UInt64(jobs.available);
    row["visited"]=Json::UInt64(jobs.visited);
    result["bindings"].append(row);
  }
  auto& guides=result["guides"];
  guides["proposed"]=Json::UInt64(search.proposed);
  guides["filtered"]=Json::UInt64(search.filtered);
  guides["prescreened"]=Json::UInt64(search.prescreened);
  guides["routed"]=Json::UInt64(search.routed);
  result["endpoints"]=Json::arrayValue;
  for(const auto& [key,endpoint] : search.endpoints) {
    Json::Value row;
    row["stage"]=key.first;
    row["target_ordinal"]=Json::UInt64(key.second);
    row["probes"]=Json::UInt64(endpoint.probes);
    row["ik_calls"]=Json::UInt64(endpoint.ik_calls);
    row["wall_s"]=endpoint.wall_s;
    row["terminal_failures"]=Json::objectValue;
    for(const auto& [reason,count] : endpoint.terminal_failures)
      row["terminal_failures"][reason]=Json::UInt64(count);
    result["endpoints"].append(row);
  }
  auto& prefix=result["pickup_prefix"];
  prefix["hits"]=Json::UInt64(search.prefix_hits);
  prefix["failures"]=Json::UInt64(search.prefix_failures);
  prefix["ik_calls_saved"]=Json::UInt64(search.ik_calls_saved);
  prefix["checks_saved"]=Json::UInt64(search.checks_saved);
  result["route_prefix"]["hits"]=Json::UInt64(search.route_prefix_hits);
  result["route_prefix"]["samples_saved"]=Json::UInt64(search.route_samples_saved);
  result["endpoint_memo"]["hits"]=Json::UInt64(search.memo_hits);
  result["endpoint_memo"]["ik_calls_saved"]=Json::UInt64(search.memo_ik_calls_saved);
  auto& wall=result["wall_s"];
  wall["placement"]=search.placement_s;
  wall["binding"]=search.binding_s;
  wall["scenes"]=search.scenes_s;
  wall["guides"]=search.guides_s;
  wall["prescreen"]=search.prescreen_s;
  wall["route"]=search.route_s;
  result["deadline_phase"]=search.deadline_phase;
  return result;
}

Json::Value write_certificate(const core::CertificationResult& certificate) {
  Json::Value result;
  result["accepted"]=certificate.accepted;result["native_all_valid"]=certificate.native_all_valid;
  result["capture_complete"]=certificate.capture_complete;result["reason"]=certificate.reason;
  result["request_path"]=certificate.request_path;result["request_sha256"]=certificate.request_sha256;
  result["response_path"]=certificate.response_path;result["response_sha256"]=certificate.response_sha256;
  result["request_bytes"]=Json::UInt64(certificate.request_bytes);result["response_bytes"]=Json::UInt64(certificate.response_bytes);
  result["rpc_s"]=certificate.rpc_s;result["capture_s"]=certificate.capture_s;result["elapsed_s"]=certificate.elapsed_s;
  result["workers_active"]=Json::UInt64(certificate.workers_active);return result;
}
Json::Value write_failed_motion(const core::MotionPath& path) {
  Json::Value result;
  result["recorded"]=path.failure_recorded;
  if(path.failure_recorded) {
    result["target"]=core::write_pose(path.failure_target);
    result["seed"]=core::write_joints(path.failure_seed);result["state"]=core::write_joints(path.failure_state);
    result["waypoint_index"]=Json::UInt64(path.failure_waypoint_index);
    result["segment_index"]=Json::UInt64(path.failure_segment_index);
    result["segment_count"]=Json::UInt64(path.failure_segment_count);
  }
  return result;
}
Json::Value dispatch(const Json::Value& request, core::SceneOwner* scene,core::CertificationAdapter* certification) {
  const double core_start=core::DeadlineOwner::steady_seconds();
  const auto operation=request["operation"].asString();Json::Value result;
  // No operation in this adapter can issue an execution certificate.
  result["execution_authority"]=false;
  const double request_start=request.get("request_start_steady_s",core::DeadlineOwner::steady_seconds()).asDouble();
  core::DeadlineOwner deadline(core::certification_reserve_s,core::response_reserve_s,core::DeadlineOwner::steady_seconds,request_start);
  auto more=[&] { return deadline.search_allowed(); };
  if (operation=="contact_proposals") {
    const auto& domain=request["domain"];
    const double cell=domain["cell_size_m"].asDouble();
    if(!std::isfinite(cell) || cell<=0. || domain["shape"].size()!=2 || domain["origin_uv_top_m"].size()!=2)
      throw std::invalid_argument("OBSERVED_CONTACT_DOMAIN_REQUIRED");
    const double nu=domain["shape"][0].asDouble(),nv=domain["shape"][1].asDouble();
    if(nu<1 || nv<1 || nu*nv>1000000)throw std::invalid_argument("CONTACT_DOMAIN_SIZE");
    const double u0=domain["origin_uv_top_m"][0].asDouble(),v0=domain["origin_uv_top_m"][1].asDouble();
    if(!std::isfinite(u0) || !std::isfinite(v0))throw std::invalid_argument("CONTACT_DOMAIN_ORIGIN");
    result["queries"]=Json::arrayValue;
    // Inset tops leave less room for a fixed footprint on the shorter axis.
    // Keep the outer probes and split the quarter span into interior tiers.
    const double inner_u=nu>nv ? .1875 : .125;
    const double inner_v=nv>nu ? .1875 : .125;
    const std::array<std::pair<double,double>,12> offsets{{
        {0.,0.},{-.25,0.},{.25,0.},{0.,-.25},{0.,.25},{-.25,-.25},{.25,.25},{-.25,.25},
        {-inner_u,0.},{inner_u,0.},{0.,-inner_v},{0.,inner_v}}};
    for(const auto& offset : offsets)for(int yaw : {0,90,180,270}) {
      Json::Value query;query["center_uv_top_m"]=Json::arrayValue;
      query["center_uv_top_m"].append(u0+nu*cell*(.5+offset.first));
      query["center_uv_top_m"].append(v0+nv*cell*(.5+offset.second));query["yaw_rad"]=yaw*core::pi/180.;
      query["query_id"]="contact-"+std::to_string(result["queries"].size());result["queries"].append(query);
    }
    result["permission"]="PROPOSAL_ONLY_REQUIRES_OBSERVED_QUALITY";
  } else if (operation=="placements" || operation=="select") {
    auto geometry=core::read_geometry(request["scene"]);
    if (scene) geometry.release_reach=scene->wrist_reach();
    if (operation=="placements") {
      const auto box=core::read_box(request["box"]);
      const auto batch=core::PlacementRegions().generate(geometry,box,64,more);
      result["placements"]=Json::arrayValue;
      for (const auto& p : batch.placements) {
        auto value=core::write_placement(p);value["bindings"]=Json::arrayValue;
        for (const auto& binding : core::bind_grasps(geometry,box,p,32)) value["bindings"].append(core::write_binding(binding));
        result["placements"].append(value);
      }
      result["considered"]=Json::UInt64(batch.considered);result["rejected"]=Json::UInt64(batch.rejected);
      result["truncated"]=batch.truncated;
    } else {
      std::vector<core::Box> boxes;for (const auto& b : request["boxes"]) boxes.push_back(core::read_box(b));
      result["selections"]=Json::arrayValue;
      for (const auto& selection : core::select_lookahead(geometry,boxes,core::SearchConfig{},more)) {
        auto value=core::write_binding(selection.first);value["predicted_volume_m3"]=selection.predicted_volume_m3;
        value["predicted_count"]=Json::UInt64(selection.predicted_count);value["expanded"]=Json::UInt64(selection.expanded);
        result["selections"].append(value);
      }
    }
  } else {
    if (!scene) throw std::invalid_argument("STATIC_MODEL_REQUIRED");
    if (request.isMember("scene_cdr_path")) {
      result["cache_hit"]=scene->acquire(core::read_file(request["scene_cdr_path"].asString()),
          request["scene_sha256"].asString(),request["model_sha256"].asString(),request["observation_identity"].asString());
    }
    result["scene_generation"]=Json::UInt64(scene->generation());result["scene_identity"]=scene->identity();
    if(operation=="retime_route") {
      const auto raw=core::read_file(request["request_path"].asString());
      if(core::sha256(raw)!=request["request_sha256"].asString())throw std::invalid_argument("RETIME_REQUEST_SHA_MISMATCH");
      auto route=core::deserialize_route(raw);
      if(route.legs.size()!=6)throw std::invalid_argument("SIX_LEGS_REQUIRED");
      // Offline/simulation only. Keep the six reported bounds tied to the
      // exact parameters used to produce the splines.
      const core::TimingLimits limits{};
      result["n_samples"]=Json::arrayValue;
      for(std::size_t i=0;i<route.legs.size();++i) {
        core::MotionPath path;
        for(const auto& point : route.legs[i].knots.points) {
          if(point.positions.size()!=6)throw std::invalid_argument("SIX_RAW_JOINTS_REQUIRED");
          core::Joints q;std::copy_n(point.positions.begin(),6,q.begin());path.knots.push_back(q);
        }
        route.legs[i]=core::time_parameterize(path,i,{},limits);result["n_samples"].append(route.legs[i].n_samples);
      }
      route.joint_velocity_limits.assign(6,limits.velocity);
      route.joint_acceleration_limits.assign(6,limits.acceleration);
      route.max_sample_dt_ns=1e7;route.route_digest=core::sha256(core::serialize_route(route));
      const auto retimed=core::serialize_route(route);core::write_new_file(request["draft_path"].asString(),retimed);
      result["draft_sha256"]=core::sha256(retimed);result["complete"]=true;
    } else if(operation=="certify_route") {
      if(!certification)throw std::invalid_argument("DIRECT_CERTIFICATION_NOT_READY");
      const auto raw=core::read_file(request["request_path"].asString());
      if(core::sha256(raw)!=request["request_sha256"].asString())throw std::invalid_argument("CERTIFICATE_REQUEST_SHA_MISMATCH");
      auto route=core::deserialize_route(raw);
      for(const auto* row : {&route.joint_velocity_limits, &route.joint_acceleration_limits}) {
        if(row->size()!=6 || !std::all_of(row->begin(),row->end(),
            [](double v){return std::isfinite(v) && v>0.;}))
          throw std::invalid_argument("INVALID_TIMING_LIMIT");
      }
      result["certificate"]=write_certificate(certification->certify(route,deadline,request["capture_folder"].asString(),scene->model_sha()));
    } else if (operation=="decide" || operation=="replay_first_attempt") {
      if (request["geometry"].isMember("cargo_scene_sha256") &&
          request["geometry"]["cargo_scene_sha256"]!=request["scene_sha256"])
        throw std::invalid_argument("CARGO_SCENE_IDENTITY_MISMATCH");
      const auto geometry=core::read_geometry(request["geometry"]);
      std::vector<core::Box> boxes;for(const auto& box : request["boxes"])boxes.push_back(core::read_box(box));
      core::Opening opening;opening.container_from_opening=core::read_pose(request["opening"]["container_from_opening"]);
      for(unsigned i=0;i<2;++i) {opening.lower_uv[i]=request["opening"]["lower_uv"][i].asDouble();opening.upper_uv[i]=request["opening"]["upper_uv"][i].asDouble();}
      const bool replay=operation=="replay_first_attempt";
      const bool explicit_backend=request.isMember("motion_backend");
      auto port=explicit_backend ? core::configure_motion(request,result) : nullptr;
      const core::MotionSelection motion{port.get()};
      core::JointDraft decision;
      core::SearchConfig config;
      config.vertical=core::read_vertical_policy(request);
      if(config.vertical.adaptive) result["policy_digest"]=config.vertical.digest;
      if (request.isMember("timing_limits")) {
        const auto& limits=request["timing_limits"];
        auto tighten=[&](const char* key,double& value) {
          if (!limits[key].isNumeric() || !std::isfinite(limits[key].asDouble()) ||
              !(limits[key].asDouble()>0.))
            throw std::invalid_argument("INVALID_TIMING_LIMIT");
          value=std::min(value,limits[key].asDouble());
        };
        tighten("velocity",config.timing.velocity);
        tighten("acceleration",config.timing.acceleration);
      }
      config.require_opening_knot=request.get("require_opening_knot",false).asBool();
      // Optional planning reservation for protected tool/arm pairs. Absent keeps
      // the 2 mm default; the independent 0 mm acceptance audit is unreachable here.
      if (request.isMember("tool_arm_planning_margin_m")) {
        const auto& margin=request["tool_arm_planning_margin_m"];
        const double value=margin.isNumeric()?margin.asDouble():0.;
        if (!margin.isNumeric() || !std::isfinite(value) ||
            value<core::SearchConfig{}.tool_arm_planning_margin_m)
          throw std::invalid_argument("INVALID_TOOL_ARM_PLANNING_MARGIN");
        config.tool_arm_planning_margin_m=value;
      }
      if (request.isMember("candidate_limit")) {
        const auto& limit=request["candidate_limit"];
        if (!limit.isUInt() || limit.asUInt()==0 || limit.asUInt()>config.placements_per_box)
          throw std::invalid_argument("INVALID_CANDIDATE_LIMIT");
        config.placements_per_box=limit.asUInt();
      }
      try {
        decision=core::decide(*scene,geometry,boxes,opening,core::read_joints(request["start"]),
                              request["request_id"].asString(),deadline,replay,motion,config);
      } catch(const core::MotionProtocolError& error) {
        result["status"]="INPUT_INVALID";result["reason"]=error.what();result["complete"]=false;
        return result;
      }
      if(config.vertical.adaptive && !replay) {
        result["scheduler_version"]="contact-scene-prefix-v2";
        result["search"]=write_search(decision.search);
      }
      if(decision.route.crossing) {
        const auto& crossing=*decision.route.crossing;
        auto& row=result["opening_crossing"];
        row["intersecting_samples"]=Json::UInt64(crossing.intersecting_samples);
        if(std::isfinite(crossing.minimum_clearance_m))row["minimum_clearance_m"]=crossing.minimum_clearance_m;
        row["valid"]=crossing.failure.empty();row["failure"]=crossing.failure;
      }
      result["complete"]=decision.complete;result["reason"]=decision.reason;result["attempts"]=Json::arrayValue;
      result["grouped_bindings"]=Json::arrayValue;
      for(const auto& pair:decision.grouped_bindings) {
        Json::Value entry;
        entry["representative"]=pair.first;
        entry["equivalent"]=pair.second;
        result["grouped_bindings"].append(entry);
      }
      result["ik_prescreen_s"]=decision.ik_prescreen_s;
      result["synthesis_s"]=decision.synthesis_s;result["sample_validation_s"]=decision.sample_validation_s;
      result["timing"]["ik_prescreen_s"]=decision.ik_prescreen_s;
      result["timing"]["synthesis_s"]=decision.synthesis_s;
      result["timing"]["online_check_s"]=decision.online_check_s;
      for(const auto& attempt : decision.attempts) {
        auto row=core::write_binding(attempt.binding);row["reason"]=attempt.reason;row["completed_legs"]=Json::UInt64(attempt.route_legs);
        row["failed_leg_index"]=Json::UInt64(attempt.failed_leg_index);
        row["motion_failure"]=write_failed_motion(attempt.failed_motion);
        row["failed_motion_knots"]=Json::arrayValue;
        for(const auto& q : attempt.failed_motion.knots)row["failed_motion_knots"].append(core::write_joints(q));
        row["pedestal_overflight"]=attempt.pedestal_overflight;
        if(!attempt.guide_id.empty())row["guide_id"]=attempt.guide_id;
        if(!attempt.lateral_variant.empty())row["lateral_variant"]=attempt.lateral_variant;
        row["stage_timings"]=Json::arrayValue;
        for(std::size_t i=0;i<6;++i) {
          Json::Value stage;stage["leg_index"]=Json::UInt64(i);stage["synthesis_s"]=attempt.synthesis_s[i];
          stage["sample_validation_s"]=attempt.sample_validation_s[i];row["stage_timings"].append(stage);
        }
        row["endpoint_probes"]=Json::arrayValue;
        for(const auto& probe : attempt.endpoints) {
          Json::Value entry;entry["endpoint"]=probe.endpoint;entry["reason"]=probe.reason;entry["valid"]=probe.valid;
          entry["target"]=core::write_pose(probe.target);entry["seed"]=core::write_joints(probe.seed);
          entry["solution"]=core::write_joints(probe.solution);entry["iterations"]=Json::UInt64(probe.iterations);
          entry["seeds"]=Json::arrayValue;
          for(const auto& seed : probe.seeds)entry["seeds"].append(core::write_joints(seed));
          if(std::isfinite(probe.position_error_m))entry["position_error_m"]=probe.position_error_m;
          if(std::isfinite(probe.orientation_error_rad))entry["orientation_error_rad"]=probe.orientation_error_rad;
          entry["raw_branch_distance_rad"]=probe.raw_branch_distance_rad;row["endpoint_probes"].append(entry);
        }
        result["attempts"].append(row);
      }
      if(replay) {
        const auto raw=core::serialize_route(decision.route.request);
        core::write_new_file(request["failure_path"].asString(),raw);
        result["failure_route_path"]=request["failure_path"];result["failure_route_sha256"]=core::sha256(raw);
        result["offline_replay_only"]=true;
      }
      if(decision.complete && !replay) {
        result["selected"]=core::write_binding(decision.selected);result["predicted_volume_m3"]=decision.predicted_volume_m3;
        if(config.vertical.adaptive) {
          const auto& chosen=*decision.chosen_vertical;
          auto& sel=result["selected"];
          sel["world_from_settled_tool"]=sel["world_from_release_tool"];
          core::Pose actual=decision.selected.world_from_release_tool;
          actual.translation()+=decision.selected.release_gap_m*geometry.world_from_container.linear().col(2);
          sel["world_from_release_tool"]=core::write_pose(actual);
          Json::Value vertical;
          vertical["release_gap_m"]=chosen.release_gap_m;
          vertical["crossing_above_settled_m"]=chosen.crossing_above_settled_m;
          vertical["entry_above_release_m"]=chosen.entry_above_release_m;
          vertical["retreat_above_release_m"]=chosen.retreat_above_release_m;
          vertical["guide_id"]=chosen.guide_id;
          sel["chosen_vertical"]=vertical;
        }
        for (const auto& phase : decision.phase_identities) result["phase_identities"].append(phase);
        result["selected"]["contact_sha256"]=decision.selected.contact.observation_id;
        result["selected"]["place_entry"]=core::write_pose(decision.entry);
        result["selected"]["place_retreat"]=core::write_pose(decision.retreat);
        if(request.get("direct_certification",false).asBool()) {
          if(!certification)throw std::invalid_argument("DIRECT_CERTIFICATION_NOT_READY");
          result["certificate"]=write_certificate(certification->certify(decision.route.request,deadline,request["capture_folder"].asString(),scene->model_sha()));
        } else {
          const auto raw=core::serialize_route(decision.route.request);core::write_new_file(request["draft_path"].asString(),raw);
          result["draft_sha256"]=core::sha256(raw);
          // The live adapter builds its own independent certification scenes.
          // Keep the full draft on disk, but avoid decoding its obstacle arrays
          // just to recover six trajectories. Bind both byte streams together.
          if(request.isMember("motion_path")) {
            auto& route=decision.route.request;
            if(route.load_state_scenes.size()!=3)throw std::logic_error("MISSING_PHASE_SCENES");
            route.load_state_scenes.clear();
            const auto motion_only=core::serialize_route(route);
            core::write_new_file(request["motion_path"].asString(),motion_only);
            result["draft_motion_sha256"]=core::sha256(raw+motion_only);
          }
        }
        result["raw_minimum_m"]=decision.route.raw_minimum_m;
        result["tilt"]=Json::arrayValue;
        for(const auto& proof : decision.route.tilt) {Json::Value row;row["certified"]=proof.certified;
          row["maximum_upper_deg"]=proof.maximum_upper_rad*180./core::pi;result["tilt"].append(row);}
      }
      result["last_route_diagnostics"]=Json::arrayValue;
      if(decision.route.failed_timed_leg) {
        auto failure=decision.route.request;failure.legs={*decision.route.failed_timed_leg};
        const auto raw=core::serialize_route(failure);
        const auto path=request.get("capture_folder",request.get("draft_path","failed_route")).asString()+"-failed-route.cdr";
        core::write_new_file(path,raw);result["failed_timed_route"]["path"]=path;
        result["failed_timed_route"]["sha256"]=core::sha256(raw);
        result["failed_timed_route"]["leg_index"]=Json::UInt64(decision.route.failed_leg_index);
        result["failed_timed_route"]["sample_index"]=Json::UInt64(decision.route.failed_sample_index);
      }
      for(unsigned i=0;i<6;++i) {
        Json::Value row;row["leg_index"]=i;
        row["synthesis_s"]=decision.route.synthesis_s[i];row["sample_validation_s"]=decision.route.sample_validation_s[i];
        row["sampled_states"]=Json::UInt64(decision.route.sampled_states[i]);
        row["reason"]=decision.route.paths[i].reason;row["knots"]=Json::arrayValue;
        row["failure"]=write_failed_motion(decision.route.paths[i]);
        for(const auto& q : decision.route.paths[i].knots)row["knots"].append(core::write_joints(q));
        result["last_route_diagnostics"].append(row);
      }
    } else if (operation=="joint_bindings") {
      if (request["geometry"].isMember("cargo_scene_sha256") &&
          request["geometry"]["cargo_scene_sha256"]!=request["scene_sha256"])
        throw std::invalid_argument("CARGO_SCENE_IDENTITY_MISMATCH");
      const auto geometry=core::read_geometry(request["geometry"]);
      const auto box=core::read_box(request["box"]);
      std::vector<core::Joints> seeds;for(const auto& q : request["seeds"]) seeds.push_back(core::read_joints(q));
      if(seeds.empty() || seeds.size()>16) throw std::invalid_argument("EXPLICIT_BOUNDED_SEEDS_REQUIRED");
      const auto batch=core::PlacementRegions().generate(geometry,box,64,more);
      result["attempts"]=Json::arrayValue;result["solutions"]=Json::arrayValue;
      for(const auto& placement : batch.placements) {
        for(const auto& binding : core::bind_grasps(geometry,box,placement,32)) {
          if(!more() || result["solutions"].size()>=8) break;
          Json::Value attempt=core::write_binding(binding);
          auto phases=core::build_phase_scenes(*scene,box,binding,geometry.world_from_container);
          auto pick=core::deterministic_ik(*phases.owners[0],binding.world_from_pick_tool,seeds,more);
          attempt["pick_solutions"]=Json::UInt64(pick.solutions.size());attempt["pick_reason"]=pick.last_reason;
          if(pick.solutions.empty()) {attempt["reason"]="PICK_ATTEMPT_FAILED_NOT_INFEASIBILITY";result["attempts"].append(attempt);continue;}
          auto release=binding.world_from_release_tool;release.translation()+=geometry.world_from_container.linear()*core::Vector3(0.,0.,.05);
          auto place_seeds=pick.solutions;place_seeds.insert(place_seeds.end(),seeds.begin(),seeds.end());
          auto place=core::deterministic_ik(*phases.owners[1],release,place_seeds,more);
          attempt["place_solutions"]=Json::UInt64(place.solutions.size());attempt["place_reason"]=place.last_reason;
          if(place.solutions.empty()) {attempt["reason"]="PLACE_ATTEMPT_FAILED_NOT_INFEASIBILITY";result["attempts"].append(attempt);continue;}
          attempt["reason"]="BOUND_ENDPOINTS_REQUIRE_FULL_ROUTE_CERTIFICATION";
          attempt["pick_joints"]=Json::arrayValue;attempt["release_joints"]=Json::arrayValue;
          for(const auto& q : pick.solutions) attempt["pick_joints"].append(core::write_joints(q));
          for(const auto& q : place.solutions) attempt["release_joints"].append(core::write_joints(q));
          result["attempts"].append(attempt);result["solutions"].append(attempt);
        }
        if(!more() || result["solutions"].size()>=8) break;
      }
      result["interrupted"]=!more();
    } else if (operation=="scene") {
      const auto checked=scene->check(core::read_joints(request["q"]),request.get("margin_m",.002).asDouble(),
                                       request.get("exact_distance",true).asBool());
      result["valid"]=checked.valid;result["reason"]=checked.reason;
      if (std::isfinite(checked.tool_arm_raw_minimum_m)) result["tool_arm_raw_minimum_m"]=checked.tool_arm_raw_minimum_m;
      else result["tool_arm_raw_minimum_m"]=Json::nullValue;
      const auto counters=scene->check_counters();
      result["check_counters"]["boolean_queries"]=Json::UInt64(counters.boolean_queries);
      result["check_counters"]["tolerant_queries"]=Json::UInt64(counters.tolerant_queries);
      result["check_counters"]["exact_distance_queries"]=Json::UInt64(counters.exact_distance_queries);
      result["check_counters"]["distance_bound_hits"]=Json::UInt64(counters.distance_bound_hits);
    } else if (operation=="audit_route") {
      // Explicit offline audit: excluded from planning latency and never returns PLAN_READY.
      const auto raw=core::read_file(request["request_path"].asString());
      if (core::sha256(raw)!=request["request_sha256"].asString()) throw std::invalid_argument("AUDIT_REQUEST_SHA_MISMATCH");
      const auto route=core::deserialize_route(raw);
      std::vector<std::unique_ptr<core::SceneOwner>> owners;
      for (const auto& phase : route.load_state_scenes) owners.push_back(scene->phase(phase,core::sha256(raw)));
      double minimum=INFINITY;std::size_t checked=0,invalid=0;
      result["legs"]=Json::arrayValue;
      for (const auto& leg : route.legs) {
        if (leg.n_samples<2 || leg.sample_positions_flat.size()!=6*leg.n_samples ||
            leg.load_state_index>=owners.size() || leg.n_samples>100000)
          throw std::invalid_argument("AUDIT_SAMPLE_CONTRACT");
        const auto& owner=*owners[leg.load_state_index];
        std::unique_ptr<core::SceneOwner> lift;
        if (!leg.pickup_departure.support_object_id.empty()) {
          if (leg.edge_id!="pick_lift" || !leg.carrying || leg.load_state_index!=1 ||
              leg.support_object_id!=leg.pickup_departure.support_object_id)
            throw std::invalid_argument("PICKUP_SUPPORT_PHASE_OR_PAIR_MISMATCH");
          lift=owner.lift_phase(leg.support_payload_id,leg.pickup_departure);
        }
        double leg_minimum=INFINITY;std::size_t leg_invalid=0;
        for (std::size_t i=0;i<leg.n_samples;++i) {
          core::Joints q;std::copy_n(leg.sample_positions_flat.begin()+6*i,6,q.begin());
          const bool ordered=!lift || lift->observe_lift(q,i+1==leg.n_samples);
          const auto verdict=(lift ? *lift : owner).check(q,0.);
          leg_minimum=std::min(leg_minimum,verdict.tool_arm_raw_minimum_m);
          leg_invalid+=!ordered || !verdict.valid;++checked;
        }
        minimum=std::min(minimum,leg_minimum);invalid+=leg_invalid;
        Json::Value row;row["edge_id"]=leg.edge_id;row["n_samples"]=leg.n_samples;
        row["invalid_samples"]=Json::UInt64(leg_invalid);
        row["raw_minimum_m"]=std::isfinite(leg_minimum)?Json::Value(leg_minimum):Json::Value(Json::nullValue);
        result["legs"].append(row);
      }
      result["checked_samples"]=Json::UInt64(checked);result["invalid_samples"]=Json::UInt64(invalid);
      result["raw_minimum_m"]=std::isfinite(minimum)?Json::Value(minimum):Json::Value(Json::nullValue);
      result["valid"]=checked>0 && invalid==0 && minimum>=0.;
    } else if (operation=="route") {
      if (request["phase_scenes"].size()!=3 || request["leg_targets"].size()!=6)
        throw std::invalid_argument("THREE_PHASES_SIX_LEGS_REQUIRED");
      std::array<std::unique_ptr<core::SceneOwner>,3> owners;
      std::array<const core::SceneOwner*,3> phases;
      std::array<std::vector<core::Pose>,6> targets;
      // A phase is another immutable view of the same statically loaded robot.
      for (unsigned i=0;i<3;++i) {
        const auto& input=request["phase_scenes"][i];
        scene->acquire(core::read_file(input["path"].asString()),input["sha256"].asString(),
                       request["model_sha256"].asString(),input["identity"].asString());
        owners[i]=scene->phase(scene->message(),scene->identity());phases[i]=owners[i].get();
      }
      for (unsigned i=0;i<6;++i) for (const auto& target : request["leg_targets"][i]) targets[i].push_back(core::read_pose(target));
      auto draft=core::generate_route(phases,targets,core::read_joints(request["start"]),
          core::read_pose(request["box_from_tool"]),request["request_id"].asString(),deadline);
      result["complete"]=draft.complete;result["reason"]=draft.reason;
      result["paths"]=Json::arrayValue;
      for (const auto& path : draft.paths) {
        Json::Value row;row["complete"]=path.complete;row["reason"]=path.reason;row["knots"]=Json::arrayValue;
        for (const auto& q : path.knots) row["knots"].append(core::write_joints(q));
        result["paths"].append(row);
      }
      result["workers_active_during_certificate"]=Json::UInt64(deadline.worker_count());
      result["tilt"]=Json::arrayValue;
      for (unsigned i=0;i<6;++i) {
        Json::Value proof;proof["certified"]=draft.tilt[i].certified;
        proof["maximum_observed_deg"]=draft.tilt[i].maximum_observed_rad*180./core::pi;
        proof["maximum_upper_deg"]=draft.tilt[i].maximum_upper_rad*180./core::pi;
        proof["intervals"]=Json::UInt64(draft.tilt[i].intervals);result["tilt"].append(proof);
      }
      if (draft.complete) {
        const auto raw=core::serialize_route(draft.request);
        core::write_new_file(request["draft_path"].asString(),raw);
        result["draft_sha256"]=core::sha256(raw);result["raw_minimum_m"]=draft.raw_minimum_m;
        result["n_samples"]=Json::arrayValue;
        for (const auto& leg : draft.request.legs) result["n_samples"].append(leg.n_samples);
      }
    } else if (operation=="jacobian") {
      const auto jacobian=scene->jacobian(core::read_joints(request["q"]));result["world_jacobian"]=Json::arrayValue;
      for (int r=0;r<6;++r) {Json::Value row(Json::arrayValue);for(int c=0;c<6;++c) row.append(jacobian(r,c));result["world_jacobian"].append(row);}
    } else if (operation=="fk") result["world_from_tool"]=core::write_pose(scene->tool_pose(core::read_joints(request["q"])));
    else if (operation=="ik") {
      std::vector<core::Joints> seeds;for (const auto& q : request["seeds"]) seeds.push_back(core::read_joints(q));
      const auto solved=core::deterministic_ik(*scene,core::read_pose(request["target"]),seeds,more);
      result["solutions"]=Json::arrayValue;for (const auto& q : solved.solutions) result["solutions"].append(core::write_joints(q));
      result["iterations"]=Json::UInt64(solved.iterations);result["interrupted"]=solved.interrupted;
      result["last_reason"]=solved.last_reason;result["last_joints"]=core::write_joints(solved.last_joints);
      if(std::isfinite(solved.position_error_m)) result["position_error_m"]=solved.position_error_m;
      if(std::isfinite(solved.orientation_error_rad)) result["orientation_error_rad"]=solved.orientation_error_rad;
    } else if (operation=="path") {
      std::vector<core::Pose> targets;for (const auto& p : request["waypoints"]) targets.push_back(core::read_pose(p));
      auto path=core::constrained_tool_path(*scene,core::read_joints(request["start"]),targets,
          core::read_pose(request["box_from_tool"]),request["loaded"].asBool(),more);
      result["complete"]=path.complete;result["reason"]=path.reason;result["knots"]=Json::arrayValue;
      for (const auto& q : path.knots) result["knots"].append(core::write_joints(q));
      result["ik_iterations"]=Json::UInt64(path.ik_iterations);
    } else if (operation=="tilt") {
      auto proof=core::prove_tilt_interval(core::read_joints(request["begin"]),core::read_joints(request["end"]),
          core::read_pose(request["box_from_tool"]),[&](const core::Joints& q){return scene->tool_pose(q);},more);
      result["certified"]=proof.certified;result["reason"]=proof.reason;
      result["maximum_observed_deg"]=proof.maximum_observed_rad*180./core::pi;
      result["maximum_upper_deg"]=proof.maximum_upper_rad*180./core::pi;
      result["intervals"]=Json::UInt64(proof.intervals);
    } else throw std::invalid_argument("UNKNOWN_OPERATION");
  }
  result["status"]="DIAGNOSTIC_RESULT_REQUIRES_CERTIFICATION";result["elapsed_s"]=deadline.elapsed();
  result["search_accounted_bytes"]=Json::UInt64(deadline.memory_bytes());
  result["search_peak_reserved_bytes"]=Json::UInt64(deadline.memory_peak());
  if(operation=="decide" || operation=="replay_first_attempt") {
    auto& timing=result["timing"];
    const auto certificate=result.get("certificate",Json::Value(Json::objectValue));
    timing["cert_rpc_s"]=certificate.get("rpc_s",0.);
    timing["cert_capture_s"]=certificate.get("capture_s",0.);
    const double core_s=core::DeadlineOwner::steady_seconds()-core_start;
    timing["core_dispatch_s"]=core_s;
    timing["core_measured_residual_s"]=core_s-timing["ik_prescreen_s"].asDouble()-timing["synthesis_s"].asDouble()
        -timing["online_check_s"].asDouble()-timing["cert_rpc_s"].asDouble()-timing["cert_capture_s"].asDouble();
  }
  return result;
}
}
int main(int argc, char** argv) {
  try {
    std::unique_ptr<core::SceneOwner> scene;
    std::unique_ptr<core::CertificationAdapter> certification;
    if (argc==3) scene=std::make_unique<core::SceneOwner>(core::read_file(argv[1]),core::read_file(argv[2]));
    else if (argc!=1) throw std::invalid_argument("usage: decision_core_cli [model.urdf model.srdf]");
    if(const char* direct=std::getenv("ELFIN_DIRECT_CERTIFICATION");direct && std::string(direct)=="1") {
      certification=std::make_unique<core::CertificationAdapter>();
      if(!certification->wait_for_service(15.))throw std::runtime_error("DIRECT_CERTIFICATE_SERVICE_NOT_READY");
    }
    Json::StreamWriterBuilder writer;writer["indentation"]="";writer["precision"]=17;
    Json::Value ready;ready["ready"]=true;ready["model_sha256"]=scene?scene->model_sha():"";
    ready["certification_reserve_s"]=core::certification_reserve_s;
    ready["response_reserve_s"]=core::response_reserve_s;
    std::cout<<Json::writeString(writer,ready)<<std::endl;
    const auto* timing=std::getenv("LUGGAGE_DECISION_CHECK_TIMING");
    const bool measure_checks=timing && std::string_view(timing)=="1";
    std::string line;
    while (std::getline(std::cin,line)) {
      Json::Value result;
      std::optional<core::CheckBreakdown> breakdown;
      try {
        if (line.size()>40*1024*1024) throw std::invalid_argument("REQUEST_SIZE_LIMIT");
        Json::CharReaderBuilder reader;reader["rejectDupKeys"]=true;reader["failIfExtra"]=true;
        std::istringstream input(line);Json::Value request;std::string errors;
        if (!Json::parseFromStream(reader,input,&request,&errors)) throw std::invalid_argument("INVALID_JSON");
        if (measure_checks) {
          const auto operation=request["operation"].asString();
          if (operation=="decide" || operation=="replay_first_attempt" || operation=="scene")
            breakdown.emplace();
        }
        result=dispatch(request,scene.get(),certification.get());
      } catch (const std::exception& e) {result["status"]="INPUT_INVALID";result["reason"]=e.what();}
      if (breakdown) {
        auto& rows=result["check_breakdown"];
        rows["endpoint"]=write_check_stage(breakdown->endpoint);
        rows["geometry"]=write_check_stage(breakdown->geometry);
        rows["timed"]=write_check_stage(breakdown->timed);
      }
      std::string response=Json::writeString(writer,result);
      if (response.size()>40*1024*1024) response="{\"status\":\"NO_CERTIFIED_PLAN_WITHIN_DEADLINE\",\"reason\":\"RESPONSE_SIZE_LIMIT\"}";
      std::cout<<response<<std::endl;
    }
    return 0;
  } catch (const std::exception& e) {std::cerr<<e.what()<<std::endl;return 2;}
}
