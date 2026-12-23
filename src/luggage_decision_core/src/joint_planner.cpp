#include "luggage_decision_core/joint_planner.hpp"
#include "luggage_decision_core/carry_guide.hpp"
#include "luggage_decision_core/release_edge_risk.hpp"
#include "route_prefix.hpp"
#include "endpoint_memo.hpp"
#include <algorithm>
#include <string_view>

namespace luggage_decision_core {
namespace {
constexpr double minimum_retreat_m=.15;

std::optional<Pose> empty_exit_guide(const SceneOwner& scene,const Pose& world_opening,
                                     const Opening& opening,const Joints& start,
                                     const EndpointProbe& approach) {
  const Pose opening_world=world_opening.inverse();
  if((opening_world*scene.tool_pose(start).translation()).x()<=0. ||
     (opening_world*approach.target.translation()).x()>=0.) return std::nullopt;

  // The shortest TCP rotation can run the wrist into its raw joint limit.
  // Take the heading and preferred side of the door from the physical joint arc.
  Joints middle{};
  for(std::size_t j=0;j<middle.size();++j) middle[j]=(start[j]+approach.solution[j])*.5;
  Pose via=scene.tool_pose(middle);
  const double preferred_u=(opening_world*via.translation()).y();
  const Eigen::Vector2d center=(opening.lower_uv+opening.upper_uv)*.5;
  const double inset=.2*(opening.upper_uv.x()-opening.lower_uv.x());
  const double u=std::clamp(preferred_u,opening.lower_uv.x()+inset,opening.upper_uv.x()-inset);
  via.translation()=world_opening*Vector3(0.,u,center.y());
  return via;
}

}
std::optional<std::array<std::vector<Pose>,6>> guide_targets(const SceneGeometry& geometry,const Binding& binding,
                                            const Opening& opening,GuidePosition position,VerticalProfile profile) {
  std::array<std::vector<Pose>,6> targets;
  const auto& pick=binding.world_from_pick_tool;
  Pose approach=pick;approach.translation()-=.25*pick.linear().col(2);
  Pose lift=pick;lift.translation()-=.35*pick.linear().col(2);
  Pose release=binding.world_from_release_tool;
  const Vector3 up=geometry.world_from_container.linear().col(2);
  release.translation()+=binding.release_gap_m*up;
  Pose entry=release;entry.translation()+=profile.entry_m*up;
  Pose retreat=release;retreat.translation()+=profile.retreat_m*up;
  targets[0]={approach};targets[1]={pick};targets[2]={lift};targets[4]={release};targets[5]={retreat};
  const Pose world_opening=geometry.world_from_container*opening.container_from_opening;
  const Eigen::Matrix3d opening_from_tool=world_opening.linear().transpose()*entry.linear();
  Vector3 minimum=Vector3::Constant(INFINITY),maximum=Vector3::Constant(-INFINITY);
  for (double x : {-1.,1.}) for(double y : {-1.,1.}) for(double z : {-1.,1.}) {
    const Vector3 corner=binding.contact.collision_dimensions_wdh.cwiseProduct(Vector3(x,y,z))*.5;
    const Vector3 projected=opening_from_tool*(binding.contact.tool_from_collision_box*corner);
    minimum=minimum.cwiseMin(projected);maximum=maximum.cwiseMax(projected);
  }
  const Eigen::Vector2d low=opening.lower_uv-minimum.tail<2>();
  const Eigen::Vector2d high=opening.upper_uv-maximum.tail<2>();
  if((low.array()>=high.array()).any()) throw std::invalid_argument("PAYLOAD_DOES_NOT_FIT_OPENING");
  const Vector3 preferred=world_opening.inverse()*entry.translation();
  Eigen::Vector2d uv=preferred.tail<2>().cwiseMax(low).cwiseMin(high);
  if(position==GuidePosition::centered)uv=(low+high)*.5;
  const bool fixed_height=profile.fixed_crossing || profile.crossing_m!=profile.entry_m;
  if(fixed_height) {
    const Vector3 gate=world_opening.inverse()*(release.translation()+profile.crossing_m*up);
    if(gate.z()<low.y() || gate.z()>high.y()) return std::nullopt;
    uv.y()=gate.z();
  }
  if(position==GuidePosition::curve_clearance || position==GuidePosition::inset) {
    const bool curve=position==GuidePosition::curve_clearance;
    const double margin_m=curve ? opening_curve_margin_m : .002;
    if(fixed_height) {
      // The profile owns V. Try at most one improvement along U, preserving
      // the nominal crossing even under a low lintel.
      const bool fits_curve=low.x()+opening_curve_margin_m<=high.x()-opening_curve_margin_m;
      if(curve!=fits_curve || low.x()+margin_m>high.x()-margin_m) return std::nullopt;
      const double shifted=std::clamp(uv.x(),low.x()+margin_m,high.x()-margin_m);
      if(shifted==uv.x()) return std::nullopt;
      uv.x()=shifted;
    } else {
      const Eigen::Vector2d inner_low=low.array()+margin_m,inner_high=high.array()-margin_m;
      if((inner_low.array()>inner_high.array()).any())return std::nullopt;
      const Eigen::Vector2d shifted=uv.cwiseMax(inner_low).cwiseMin(inner_high);
      if(shifted==uv)return std::nullopt;
      uv=shifted;
    }
  }
  const double outside=-std::max(0.,maximum.x())-.02;
  const double inside=-std::min(0.,minimum.x())+.02;
  for(double n : {outside,0.,inside}) {
    Pose target=entry;target.translation()=world_opening*Vector3(n,uv.x(),uv.y());targets[3].push_back(target);
  }
  targets[3].push_back(entry);return targets;
}

std::size_t probe_endpoint(const SceneOwner& scene,std::size_t leg,const Joints& start,
                           const std::function<bool()>& more,double margin,bool adaptive,
                           EndpointMemo* memo,EndpointProbe& probe) {
  constexpr bool precise=false;  // Prescreen uses standard IK, including fallback seeds.
  std::optional<EndpointMemo::Key> key;
  if(memo && leg>=3) {
    key=EndpointMemo::key(scene.identity(),scene.generation(),leg,probe,start,margin,precise);
    if(const auto* cached=memo->find(*key);cached && more()) {
      probe=*cached;
      return 0;
    }
  }
  const auto& previous=probe.seed;
  probe.seeds={previous};
  auto result=deterministic_ik(scene,probe.target,{previous},more,margin,precise);
  bool interrupted=result.interrupted;
  std::size_t probe_calls=1;
  probe.iterations=result.iterations;
  if(result.solutions.empty() && more()) {
    std::vector<Joints> seeds{start};
    for(std::size_t joint : {std::size_t(0),std::size_t(2),std::size_t(4)})
      for(double delta : {-.7,.7}) {
        auto alternative=previous;alternative[joint]+=delta;
        if(scene.in_bounds(alternative))seeds.push_back(alternative);
      }
    if(leg==0) {
      for(double turn : {-pi,pi}) {
        auto q=previous;
        q[0]+=turn;
        q[5]+=turn;
        if(scene.in_bounds(q)) seeds.push_back(q);
      }
    }
    result=deterministic_ik(scene,probe.target,seeds,more,margin,precise);
    interrupted|=result.interrupted;
    ++probe_calls;
    probe.seeds.insert(probe.seeds.end(),seeds.begin(),seeds.end());
    probe.iterations+=result.iterations;
  }
  // Multi-seed IK can return a solution before finishing all seeds.
  // An interrupted set cannot establish the closest raw joint branch.
  if(adaptive && !more()) interrupted=true;
  const bool expired=adaptive ? interrupted : result.interrupted;
  probe.reason=expired?"ENDPOINT_DEADLINE":result.last_reason;
  probe.solution=result.last_joints;probe.position_error_m=result.position_error_m;
  probe.orientation_error_rad=result.orientation_error_rad;
  if(!result.solutions.empty() && !(adaptive && interrupted)) {
    auto distance=[&](const Joints& q) {
      double value=0.;for(std::size_t j=0;j<6;++j)value+=std::abs(q[j]-previous[j]);return value;
    };
    const auto selected=std::min_element(result.solutions.begin(),result.solutions.end(),
        [&](const Joints& a,const Joints& b){return distance(a)<distance(b);});
    probe.valid=true;probe.solution=*selected;probe.raw_branch_distance_rad=distance(*selected);
    probe.reason="ENDPOINT_VALID_REQUIRES_FULL_ROUTE";
  }
  if(key && !interrupted) memo->remember(std::move(*key),probe,more);
  return probe_calls;
}

namespace {
// Empty until all three pickup legs succeed. Start, winding, seed policy
// and planning margin are fixed within decide().
struct PickupPrefix {
  std::vector<EndpointProbe> probes;
  std::size_t calls=0, checks=0;
};

// A scene diff shares its parent's meshes and has no retained CDR. Reserve a
// base wire image per diff as well as the owners and completed probe storage.
struct ContactSearch {
  MemoryReservation storage;
  const PickupScenes scenes;
  const std::unique_ptr<SceneOwner> strict_align;
  PickupPrefix prefix;
  RoutePrefixCache route_prefix;

  ContactSearch(DeadlineOwner& deadline,const SceneOwner& base,const Box& box,const Contact& contact,double margin)
      : storage(deadline,3*(base.retained_wire_bytes()+sizeof(SceneOwner)+sizeof(EndpointProbe)+10*sizeof(Joints))),
        scenes(build_pickup_scenes(base,box,contact,margin)),
        strict_align(scenes.pickup->alignment_phase(box.pickup_object_id.empty()?box.id:box.pickup_object_id,margin)) {}
};

bool prescreen_endpoints(const std::array<const SceneOwner*,3>& scenes,
                         std::array<std::vector<Pose>,6>& targets,const Joints& start,
                         const Vector3& up,bool overflight,const std::function<bool()>& more,
                         const SceneOwner& alignment_scene,std::vector<EndpointProbe>& evidence,
                         AcceptedEndpoints& accepted_by_leg,double margin,
                         PickupPrefix* prefix,EndpointMemo* memo,SearchDiagnostics& search) {
  const CheckBreakdown::Scope stage(&CheckBreakdown::endpoint);
  constexpr std::size_t phases[]={0,0,1,1,1,2};
  constexpr const char* names[]={"pick_approach","pick","lift","opening_or_place_entry","place_release","place_retreat"};
  Joints previous=start;
  std::size_t begin=0;
  if(prefix && !prefix->probes.empty()) {
    if(!more()) return false;
    evidence=prefix->probes;
    for(std::size_t i=0;i<3;++i) {
      if(targets[i].size()!=1 || targets[i].front().matrix()!=evidence[i].target.matrix())
        throw std::logic_error("PICKUP_PREFIX_TARGET_CHANGED");
      accepted_by_leg[i].push_back(evidence[i].solution);
    }
    previous=evidence.back().solution;
    begin=3;
    ++search.prefix_hits;
    search.ik_calls_saved+=prefix->calls;
    search.checks_saved+=prefix->checks;
  }
  std::size_t calls=0, checks=0;
  bool interrupted=false;
  for(std::size_t leg=begin;leg<targets.size();++leg) {
    const auto& scene=leg==0 ? alignment_scene : *scenes[phases[leg]];
    for(std::size_t ordinal=0;ordinal<targets[leg].size();++ordinal) {
      auto& target=targets[leg][ordinal];
      bool accepted=false;
      const Pose preferred=target;
      const bool shorter=leg==5 &&
          (preferred.translation()-targets[4].back().translation()).dot(up)>minimum_retreat_m+1e-9;
      for(std::size_t fallback=0;fallback<(shorter?2U:1U) && more();++fallback) {
        target=preferred;
        if(fallback)target.translation()=targets[4].back().translation()+minimum_retreat_m*up;
        EndpointProbe probe;probe.endpoint=names[leg];probe.target=target;probe.seed=previous;
        if(leg==3 && overflight && &target==&targets[leg].front())
          probe.endpoint="pedestal_overflight";
        const auto started=prefix ? DeadlineOwner::steady_seconds() : 0.;
        const auto before=prefix && leg<3 ? scene.check_counters().boolean_queries : 0;
        const auto probe_calls=probe_endpoint(scene,leg,start,more,margin,prefix!=nullptr,memo,probe);
        interrupted=probe.reason=="ENDPOINT_DEADLINE";
        accepted=probe.valid;
        if(accepted) {
          previous=probe.solution;
          accepted_by_leg[leg].push_back(previous);
        }
        if(!probe_calls) {
          ++search.memo_hits;
          search.memo_ik_calls_saved+=probe.seeds.size()>1 ? 2 : 1;
        } else if(prefix) {
          auto& stats=search.endpoints[{probe.endpoint,ordinal}];
          ++stats.probes;
          stats.ik_calls+=probe_calls;
          stats.wall_s+=DeadlineOwner::steady_seconds()-started;
          if(leg<3) {
            calls+=probe_calls;
            checks+=scene.check_counters().boolean_queries-before;
          }
          if(!accepted && (interrupted || !shorter || fallback))
            ++stats.terminal_failures[probe.reason];
        }
        evidence.push_back(std::move(probe));
        if(accepted || (prefix && interrupted))break;
      }
      if(!accepted) {
        if(prefix && leg<3 && !interrupted && more()) {
          ++search.prefix_failures;
        }
        return false;
      }
    }
    if(prefix && leg==2 && evidence.size()==3 && !interrupted && more()) {
      // Copy only complete evidence. Each retry restores exactly the raw
      // solution chosen for each leg and resumes with the lift seed.
      prefix->probes=evidence;
      prefix->calls=calls;
      prefix->checks=checks;
    }
  }
  return true;
}
}  // namespace

std::vector<ScheduledRound> schedule_bindings(const SceneGeometry& scene,
                                              std::vector<BindingRound> rounds,bool reserve_clear) {
  std::vector<ScheduledRound> schedule;
  if (!reserve_clear || !(scene.surface_pitch_m>0.) || scene.placed.empty()) {
    for (std::size_t c=0;c<rounds.size();++c) schedule.push_back({c,std::move(rounds[c])});
    return schedule;
  }

  // Gap rotation and reach can change both contact and gap after the beam.
  // Classify the actual jobs once, keeping the rotation within each group.
  std::vector<ScheduledRound> clear, shared;
  auto append=[](std::vector<ScheduledRound>& group,std::size_t rank,RankedBinding& job) {
    if (group.empty() || group.back().contact_rank!=rank) group.push_back({rank,{}});
    group.back().jobs.push_back(std::move(job));
  };
  for (std::size_t c=0;c<rounds.size();++c)
    for (auto& job : rounds[c])
      append(release_boundary_cells(scene,job.binding) ? shared : clear,c,job);

  // Give each directed pose its first clear job before any retries. A
  // footprint with no clear binding gets one turn after those first choices.
  std::vector<Pose> covered;
  std::vector<ScheduledRound> retries;
  for (auto* group : {&clear,&shared}) {
    for (auto& [rank,jobs] : *group) for (auto& job : jobs) {
      const auto& pose=job.binding.placement.container_from_box;
      const bool seen=std::any_of(covered.begin(),covered.end(),
          [&](const Pose& prior){return prior.matrix()==pose.matrix();});
      if (!seen) covered.push_back(pose);
      append(seen ? retries : schedule,rank,job);
    }
  }
  for (auto& round : retries) schedule.push_back(std::move(round));
  return schedule;
}

JointDraft decide(const SceneOwner& base,SceneGeometry geometry,const std::vector<Box>& boxes,
                  const Opening& opening,const Joints& start,const std::string& id,DeadlineOwner& deadline,
                  bool replay_first_attempt_only,const MotionSelection& motion,const SearchConfig& config) {
  require_pose(opening.container_from_opening);
  if(!opening.lower_uv.allFinite() || !opening.upper_uv.allFinite() ||
     (opening.lower_uv.array()>=opening.upper_uv.array()).any()) throw std::invalid_argument("OPENING_BOUNDS");
  JointDraft result;
  auto& search=result.search;
  const bool adaptive=config.vertical.adaptive && !replay_first_attempt_only;
  std::string_view stage="placement";
  auto more=[&] {
    const bool allowed=deadline.search_allowed();
    if(!allowed && search.deadline_phase.empty()) search.deadline_phase=stage;
    return allowed;
  };
  const auto pedestal=base.pedestal_bounds_world();
  geometry.release_reach=base.wrist_reach();
  // Project the aperture onto container Y, including a reversed or tilted frame.
  const auto axis=opening.container_from_opening.linear().row(1).tail<2>();
  const double center=opening.container_from_opening.translation().y()+
                      axis.dot(opening.upper_uv+opening.lower_uv)/2.;
  const double half=axis.cwiseAbs().dot(opening.upper_uv-opening.lower_uv)/2.;
  const PackingOrder order{!replay_first_attempt_only,Eigen::Vector2d(center-half,center+half)};
  const auto placement_start=DeadlineOwner::steady_seconds();
  const auto selections=select_lookahead(geometry,boxes,config,more,order);
  if(adaptive && !more()) {
    search.placement_s=DeadlineOwner::steady_seconds()-placement_start;
    result.reason="SEARCH_DEADLINE";
    return result;
  }
  const auto binding_start=DeadlineOwner::steady_seconds();
  search.placement_s=binding_start-placement_start;
  stage="binding";
  const auto rounds=schedule_bindings(geometry,binding_rounds(geometry,boxes,selections,more,config.vertical),
                                      adaptive && boxes.size()==1);
  if(adaptive) {
    // Count placements at the scheduler boundary. Expanded also includes
    // lookahead states that did not survive the bounded beam.
    for(const auto& selection : selections) {
      search.generated.record(selection.first.placement);
      search.lookahead_expanded=selection.expanded;
    }
    for(const auto& [c,round] : rounds)
      for(const auto& job : round) {
        if(c==0) search.admitted.record(job.binding.placement);
        ++search.jobs[{c,job.gap_slot}].available;
      }
  }
  search.binding_s=DeadlineOwner::steady_seconds()-binding_start;
  EndpointMemo memo(deadline);
  std::map<std::pair<std::size_t,std::size_t>,ContactSearch> contacts;
  for (const auto& [c,round] : rounds) {
    if (!more()) break;
    for (const auto& job : round) {
      if (!more()) break;
      const auto& box=boxes[job.box_index];
      const auto& binding=job.binding;
      if(!motion.external) {
        const auto prior=std::find_if(round.data(),&job,[&](const RankedBinding& other) {
          return identical_motion(boxes[other.box_index],other.binding,box,binding);
        });
        if(prior!=&job) {
          result.grouped_bindings.emplace_back(boxes[prior->box_index].id,box.id);
          continue;
        }
      }
      if(adaptive) {
        ++search.jobs[{c,job.gap_slot}].visited;
        search.visited.record(binding.placement);
      }
      stage="scenes";
      const auto scene_start=DeadlineOwner::steady_seconds();
      const auto margin=config.tool_arm_planning_margin_m;
      // Legacy and first-attempt replay keep per-job owners and probe every guide.
      if(!adaptive) contacts.clear();
      const auto key=std::make_pair(job.box_index,binding.contact.contact_index);
      auto& contact=contacts.try_emplace(key,deadline,base,box,binding.contact,margin).first->second;
      auto placed=build_placed_scene(base,box,binding,geometry.world_from_container,margin);
      const std::array<const SceneOwner*,3> owners{
          contact.scenes.pickup.get(),contact.scenes.loaded.get(),placed.get()};
      const auto& alignment_scene=*contact.strict_align;
      double guide_start=DeadlineOwner::steady_seconds();
      search.scenes_s+=guide_start-scene_start;
      if(adaptive && !more()) break;
      stage="guides";
      auto& prefix=contact.prefix;
      auto capture_replay_scenes=[&](RouteDraft& route) {
        route.request.request_id=id;route.request.scene_revision=base.identity();
        if(route.request.load_state_scenes.size()!=3) {
          route.request.load_state_scenes.clear();
          for(const auto* owner : owners)route.request.load_state_scenes.push_back(owner->message());
        }
      };
      auto check_seconds=[&] {
        double seconds=alignment_scene.check_counters().check_wall_s;
        for(const auto* owner : owners)seconds+=owner->check_counters().check_wall_s;
        return seconds;
      };
      struct Guide {
        GuidePosition position;
        bool overflight;
        VerticalProfile profile{};
        bool cargo=false;
        std::string guide_id;
        double crossing_above_settled_m=.15;
      };
      std::vector<Guide> guides;
      if(config.vertical.adaptive) {
        // Requested profiles apply at every candidate gap, the compatible
        // 50 mm gap included. One binding carries one gap, so the fair gap
        // rotation happens across binding rounds, not within this list.
        for(std::size_t j=0;j<config.vertical.profiles.size();++j) {
          const auto& requested=config.vertical.profiles[j];
          const VerticalProfile internal{requested.entry_above_release_m,requested.retreat_above_release_m,
              requested.crossing_above_settled_m-binding.release_gap_m,adaptive};
          for(auto kind : {GuidePosition::curve_clearance,GuidePosition::inset,GuidePosition::preferred}) {
            if(!adaptive && kind!=GuidePosition::preferred) continue;  // Historical first attempt.
            for(bool overflight : {true,false})
              guides.push_back({kind,overflight,internal,false,
                                "p"+std::to_string(j),requested.crossing_above_settled_m});
          }
        }
        const Guide fallback[]={{GuidePosition::curve_clearance,true,{},{},{},{}},
                                {GuidePosition::curve_clearance,false,{},{},{},{}},
                                {GuidePosition::inset,true,{},{},{},{}},
                                {GuidePosition::inset,false,{},{},{},{}},
                                {GuidePosition::preferred,true,{},{},{},{}},
                                {GuidePosition::preferred,false,{},{},{},{}},
                                {GuidePosition::centered,true,{},{},{},{}},
                                {GuidePosition::centered,false,{},{},{},{}}};
        for(std::size_t i=0;i<8;++i) {
          auto guide=fallback[i];guide.guide_id="g"+std::to_string(i);
          guide.crossing_above_settled_m=guide.profile.crossing_m+binding.release_gap_m;
          guides.push_back(guide);
        }
        if(!geometry.placed.empty())
          for(std::size_t i=0;i<3;++i) {
            const GuidePosition kinds[]={GuidePosition::curve_clearance,GuidePosition::preferred,
                                         GuidePosition::centered};
            guides.push_back({kinds[i],true,{},true,
                              "c"+std::to_string(i),VerticalProfile{}.crossing_m+binding.release_gap_m});
          }
      } else {
        if(geometry.release_reach) {
          const auto wrist=binding.world_from_release_tool*geometry.release_reach->wrist_in_tool;
          const double free=geometry.hull.upper.z()-geometry.top_clearance_m-
              (geometry.world_from_container.inverse()*wrist).z()-.05;
          const auto alternatives=vertical_alternatives(free);
          for(auto it=alternatives.rbegin();it!=alternatives.rend();++it)
            guides.push_back({GuidePosition::preferred,true,*it,{},{},{}});
          for(const auto& profile : alternatives)
            guides.push_back({GuidePosition::preferred,false,profile,{},{},{}});
        }
        const Guide original[]={{GuidePosition::curve_clearance,true,{},{},{},{}},
                                  {GuidePosition::curve_clearance,false,{},{},{},{}},
                                  {GuidePosition::inset,true,{},{},{},{}},
                                  {GuidePosition::inset,false,{},{},{},{}},
                                  {GuidePosition::preferred,true,{},{},{},{}},
                                  {GuidePosition::preferred,false,{},{},{},{}},
                                  {GuidePosition::centered,true,{},{},{},{}},
                                  {GuidePosition::centered,false,{},{},{},{}}};
        guides.insert(guides.end(),std::begin(original),std::end(original));
        if(!geometry.placed.empty()) {
          for(auto kind : {GuidePosition::curve_clearance,GuidePosition::preferred,GuidePosition::centered})
            guides.push_back({kind,true,{},true,{},{}});
        }
      }
      // For this binding only carry (including entry) and retreat vary.
      // Compare after pedestal/cargo edits and before prescreen can shorten retreat.
      std::vector<std::pair<std::vector<Pose>,Pose>> seen;
      for(const auto& guide : guides) {
        if(!more())break;
        ++search.proposed;
        if(guide.overflight && !pedestal) {++search.filtered;continue;}
        std::array<std::vector<Pose>,6> targets;
        try {
          auto proposed=guide_targets(geometry,binding,opening,guide.position,guide.profile);
          if(!proposed) {++search.filtered;continue;}
          targets=std::move(*proposed);
        }
        catch(const std::invalid_argument& error) {
          ++search.filtered;
          JointAttempt attempt;attempt.binding=binding;attempt.reason=error.what();
          attempt.guide_id=guide.guide_id;
          result.attempts.push_back(std::move(attempt));
          if(replay_first_attempt_only) {
            capture_replay_scenes(result.route);result.reason="OFFLINE_FIRST_ATTEMPT_GUIDE_FAILURE";return result;
          }
          break;
        }
        if(guide.overflight) {
          if(guide.cargo) {
            if(!cargo_passage(geometry,binding.contact,*pedestal,geometry.world_from_container*opening.container_from_opening,
                              opening.lower_uv,opening.upper_uv,targets[2].front(),targets[3])) {++search.filtered;continue;}
          } else if(guide.profile.fixed_crossing || guide.profile.entry_m!=guide.profile.crossing_m) {
            const auto gate=geometry.world_from_container*opening.container_from_opening;
            const auto turn=lateral_turn(*pedestal,binding.contact,gate,opening.lower_uv,opening.upper_uv,
                                         targets[2].front(),targets[3].front());
            if(!turn) {++search.filtered;continue;}
            targets[3].insert(targets[3].begin(),*turn);
          } else {
            const auto via=pedestal_overflight(*pedestal,binding.contact,targets[2].front(),targets[3].front());
            if (via) {
              targets[3].insert(targets[3].begin(),*via);
            } else if (!try_side_passage(*pedestal,binding.contact,
                        geometry.world_from_container*opening.container_from_opening,
                        opening.lower_uv,opening.upper_uv,targets[2].front(),targets[3])) {++search.filtered;continue;}
          }
        }
        if(adaptive) {
          const auto duplicate=[&](const auto& prior) {
            return prior.second.matrix()==targets[5].front().matrix() &&
                std::equal(prior.first.begin(),prior.first.end(),targets[3].begin(),targets[3].end(),
                           [](const Pose& a,const Pose& b){return a.matrix()==b.matrix();});
          };
          if(std::any_of(seen.begin(),seen.end(),duplicate)) {++search.filtered;continue;}
          seen.emplace_back(targets[3],targets[5].front());
        }
        JointAttempt attempt;attempt.binding=binding;attempt.pedestal_overflight=guide.overflight;
        if(guide.profile.fixed_crossing)
          attempt.lateral_variant=guide.position==GuidePosition::preferred ? "preferred" :
              guide.position==GuidePosition::inset ? "inset" : "curve_clearance";
        attempt.guide_id=guide.guide_id;
        const double prescreen_start=DeadlineOwner::steady_seconds();
        search.guides_s+=prescreen_start-guide_start;
        stage="prescreen";
        ++search.prescreened;
        const double prescreen_checks=check_seconds();
        AcceptedEndpoints accepted;
        const bool endpoints_valid=prescreen_endpoints(owners,targets,start,
            geometry.world_from_container.linear().col(2),guide.overflight,more,alignment_scene,attempt.endpoints,
            accepted,margin,adaptive ? &prefix : nullptr,adaptive && !motion.external ? &memo : nullptr,search);
        const double prescreen_wall=DeadlineOwner::steady_seconds()-prescreen_start;
        const double prescreen_check_s=check_seconds()-prescreen_checks;
        search.prescreen_s+=prescreen_wall;
        result.ik_prescreen_s+=prescreen_wall-prescreen_check_s;
        result.online_check_s+=prescreen_check_s;
        if(!endpoints_valid) {
          attempt.reason="ENDPOINT_ATTEMPT_FAILED_NOT_INFEASIBILITY";
          result.attempts.push_back(std::move(attempt));
          if(replay_first_attempt_only) {
            capture_replay_scenes(result.route);result.reason="OFFLINE_FIRST_ATTEMPT_ENDPOINT_FAILURE";return result;
          }
          guide_start=DeadlineOwner::steady_seconds();
          // A pickup failure ends this binding only. No failure survives
          // in the contact cache, and interrupted searches never publish.
          if(adaptive && (prefix.probes.empty() || !more())) break;
          stage="guides";
          continue;
        }
        stage="route";
        ++search.routed;
        const auto route_start=DeadlineOwner::steady_seconds();
        const Pose world_opening=geometry.world_from_container*opening.container_from_opening;
        const MotionAttempt attempt_context{motion.external,alignment_scene,accepted,
            {world_opening,opening.lower_uv,opening.upper_uv},binding.contact,config.require_opening_knot,&box};
        const auto exit=motion.external ? std::nullopt :
            empty_exit_guide(alignment_scene,world_opening,opening,start,attempt.endpoints.front());
        double route_check_s=0.;
        auto* cache=adaptive && !motion.external ? &contact.route_prefix : nullptr;
        const bool cached=cache && *cache;
        auto route=generate_route(owners,targets,start,binding.contact.box_from_tool,id,deadline,exit,
                                  &attempt_context,config.timing,margin,route_check_s,cache);
        if(cached && route.request.legs.size()>=3) {
          ++search.route_prefix_hits;
          for(std::size_t i=0;i<3;++i) search.route_samples_saved+=route.sampled_states[i];
        }
        guide_start=DeadlineOwner::steady_seconds();
        search.route_s+=guide_start-route_start;
        for(double seconds : route.synthesis_s)result.synthesis_s+=seconds;
        for(double seconds : route.sample_validation_s) {result.sample_validation_s+=seconds;result.synthesis_s+=seconds;}
        result.synthesis_s-=route_check_s;result.online_check_s+=route_check_s;
        attempt.reason=route.reason;attempt.route_legs=route.request.legs.size();
        attempt.synthesis_s=route.synthesis_s;attempt.sample_validation_s=route.sample_validation_s;
        if(!route.complete) {
          attempt.failed_leg_index=std::min<std::size_t>(5,route.request.legs.size());
          attempt.failed_motion=route.paths[attempt.failed_leg_index];
        }
        result.attempts.push_back(std::move(attempt));
        if(route.complete) {
          if(adaptive) search.selected.record(binding.placement);
          result.route=std::move(route);result.selected=binding;
          for (std::size_t i=0;i<owners.size();++i) result.phase_identities[i]=owners[i]->identity();
          result.entry=targets[3].back();result.retreat=targets[5].back();
          result.predicted_volume_m3=job.predicted_volume_m3;result.complete=true;
          if(config.vertical.adaptive) {
            // Echo the executed offsets. Entry and retreat come from the
            // actual poses so the retreat fallback stays visible.
            const Vector3 up=geometry.world_from_container.linear().col(2);
            Pose release=binding.world_from_release_tool;
            release.translation()+=binding.release_gap_m*up;
            ChosenVertical chosen;
            chosen.release_gap_m=binding.release_gap_m;
            chosen.crossing_above_settled_m=guide.crossing_above_settled_m;
            chosen.entry_above_release_m=(result.entry.translation()-release.translation()).dot(up);
            chosen.retreat_above_release_m=(result.retreat.translation()-release.translation()).dot(up);
            chosen.guide_id=guide.guide_id;
            result.chosen_vertical=std::move(chosen);
          }
          result.reason="DRAFT_REQUIRES_PINNED_NATIVE_CERTIFICATE";return result;
        }
        if(replay_first_attempt_only) {
          capture_replay_scenes(route);
          result.route=std::move(route);result.reason="OFFLINE_FIRST_ATTEMPT:"+result.route.reason;return result;
        }
        result.route=std::move(route);
        // Only the carry targets change across guides for this binding. A failed
        // deterministic prefix cannot improve by repeating it with another guide.
        if(result.route.request.legs.size()<3 || (adaptive && !more()))break;
        stage="guides";
      }
      if(stage=="guides") search.guides_s+=DeadlineOwner::steady_seconds()-guide_start;
    }
  }
  result.reason=more()?"NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES":"SEARCH_DEADLINE";return result;
}
}  // namespace luggage_decision_core
