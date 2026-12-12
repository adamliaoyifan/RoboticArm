#include "luggage_decision_core/joint_planner.hpp"
#include "luggage_decision_core/carry_guide.hpp"
#include <algorithm>

namespace luggage_decision_core {
namespace {
constexpr double preferred_retreat_m=.25, minimum_retreat_m=.15;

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

enum class GuidePosition { curve_clearance, inset, preferred, centered };
std::optional<std::array<std::vector<Pose>,6>> guide_targets(const SceneGeometry& geometry,const Binding& binding,
                                            const Opening& opening,GuidePosition position) {
  std::array<std::vector<Pose>,6> targets;
  const auto& pick=binding.world_from_pick_tool;
  Pose approach=pick;approach.translation()-=.25*pick.linear().col(2);
  Pose lift=pick;lift.translation()-=.35*pick.linear().col(2);
  Pose release=binding.world_from_release_tool;
  const Vector3 up=geometry.world_from_container.linear().col(2);
  release.translation()+=.05*up;
  Pose entry=release;entry.translation()+=.15*up;
  Pose retreat=release;retreat.translation()+=preferred_retreat_m*up;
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
  if(position==GuidePosition::curve_clearance || position==GuidePosition::inset) {
    const double margin_m=position==GuidePosition::curve_clearance ? .05 : .002;
    const Eigen::Vector2d inner_low=low.array()+margin_m,inner_high=high.array()-margin_m;
    if((inner_low.array()>inner_high.array()).any())return std::nullopt;
    const Eigen::Vector2d shifted=uv.cwiseMax(inner_low).cwiseMin(inner_high);
    if(shifted==uv)return std::nullopt;
    uv=shifted;
  }
  const double outside=-std::max(0.,maximum.x())-.02;
  const double inside=-std::min(0.,minimum.x())+.02;
  for(double n : {outside,0.,inside}) {
    Pose target=entry;target.translation()=world_opening*Vector3(n,uv.x(),uv.y());targets[3].push_back(target);
  }
  targets[3].push_back(entry);return targets;
}

bool prescreen_endpoints(const std::array<const SceneOwner*,3>& scenes,
                         std::array<std::vector<Pose>,6>& targets,const Joints& start,
                         const Vector3& up,bool overflight,const std::function<bool()>& more,
                         const SceneOwner& alignment_scene,std::vector<EndpointProbe>& evidence,AcceptedEndpoints* accepted_by_leg) {
  const CheckBreakdown::Scope stage(&CheckBreakdown::endpoint);
  constexpr std::size_t phases[]={0,0,1,1,1,2};
  constexpr const char* names[]={"pick_approach","pick","lift","opening_or_place_entry","place_release","place_retreat"};
  Joints previous=start;
  for(std::size_t leg=0;leg<targets.size();++leg) {
    const auto& scene=leg==0 ? alignment_scene : *scenes[phases[leg]];
    for(auto& target : targets[leg]) {
      bool accepted=false;
      const Pose preferred=target;
      for(std::size_t fallback=0;fallback<(leg==5?2U:1U) && more();++fallback) {
        target=preferred;
        if(fallback)target.translation()-=(preferred_retreat_m-minimum_retreat_m)*up;
        EndpointProbe probe;probe.endpoint=names[leg];probe.target=target;probe.seed=previous;
        if(leg==3 && overflight && &target==&targets[leg].front())
          probe.endpoint="pedestal_overflight";
        probe.seeds={previous};
        auto result=deterministic_ik(scene,target,{previous},more);
        probe.iterations=result.iterations;
        if(result.solutions.empty() && more()) {
          std::vector<Joints> seeds{start};
          for(std::size_t joint : {std::size_t(0),std::size_t(2),std::size_t(4)})
            for(double delta : {-.7,.7}) {
              auto alternative=previous;alternative[joint]+=delta;
              if(scene.in_bounds(alternative))seeds.push_back(alternative);
            }
          result=deterministic_ik(scene,target,seeds,more);
          probe.seeds.insert(probe.seeds.end(),seeds.begin(),seeds.end());
          probe.iterations+=result.iterations;
        }
        probe.reason=result.interrupted?"ENDPOINT_DEADLINE":result.last_reason;
        probe.solution=result.last_joints;probe.position_error_m=result.position_error_m;
        probe.orientation_error_rad=result.orientation_error_rad;
        if(!result.solutions.empty()) {
          auto distance=[&](const Joints& q) {
            double value=0.;for(std::size_t j=0;j<6;++j)value+=std::abs(q[j]-previous[j]);return value;
          };
          const auto selected=std::min_element(result.solutions.begin(),result.solutions.end(),
              [&](const Joints& a,const Joints& b){return distance(a)<distance(b);});
          probe.valid=true;probe.solution=*selected;probe.raw_branch_distance_rad=distance(*selected);
          probe.reason="ENDPOINT_VALID_REQUIRES_FULL_ROUTE";
          previous=*selected;accepted=true;
          if(accepted_by_leg)(*accepted_by_leg)[leg].push_back(*selected);
        }
        evidence.push_back(std::move(probe));
        if(accepted)break;
      }
      if(!accepted)return false;
    }
  }
  return true;
}
}
JointDraft decide(const SceneOwner& base,const SceneGeometry& geometry,const std::vector<Box>& boxes,
                  const Opening& opening,const Joints& start,const std::string& id,DeadlineOwner& deadline,
                  bool replay_first_attempt_only,const MotionSelection* motion) {
  require_pose(opening.container_from_opening);
  if(!opening.lower_uv.allFinite() || !opening.upper_uv.allFinite() ||
     (opening.lower_uv.array()>=opening.upper_uv.array()).any()) throw std::invalid_argument("OPENING_BOUNDS");
  auto more=[&]{return deadline.search_allowed();};
  JointDraft result;
  const auto pedestal=base.pedestal_bounds_world();
  const auto selections=select_lookahead(geometry,boxes,SearchConfig{},more);
  std::vector<std::pair<std::string,Pose>> tried;
  for(const auto& selection : selections) {
    const auto& placement=selection.first.placement;
    bool duplicate=false;
    for(const auto& old : tried) if(old.first==placement.box_id && old.second.matrix()==placement.container_from_box.matrix()) duplicate=true;
    if(duplicate)continue;
    tried.emplace_back(placement.box_id,placement.container_from_box);
    const auto found=std::find_if(boxes.begin(),boxes.end(),[&](const Box& box){return box.id==placement.box_id;});
    if(found==boxes.end())throw std::logic_error("SELECTED_BOX_NOT_VISIBLE");
    for(const auto& binding : bind_grasps(geometry,*found,placement,32)) {
      if(!more())break;
      auto phases=build_phase_scenes(base,*found,binding,geometry.world_from_container);
      const std::array<const SceneOwner*,3> owners{phases.owners[0].get(),phases.owners[1].get(),phases.owners[2].get()};
      const auto strict_align=motion ? owners[0]->alignment_phase(
          found->pickup_object_id.empty() ? found->id : found->pickup_object_id) : nullptr;
      const auto& alignment_scene=strict_align ? *strict_align : *owners[0];
      auto capture_replay_scenes=[&](RouteDraft& route) {
        route.request.request_id=id;route.request.scene_revision=base.identity();
        if(route.request.load_state_scenes.size()!=3) {
          route.request.load_state_scenes.clear();
          for(const auto* owner : owners)route.request.load_state_scenes.push_back(owner->message());
        }
      };
      auto check_seconds=[&] {
        double seconds=strict_align ? strict_align->check_counters().check_wall_s : 0.;
        for(const auto* owner : owners)seconds+=owner->check_counters().check_wall_s;
        return seconds;
      };
      struct Guide {GuidePosition position; bool overflight;};
      constexpr Guide guides[]={{GuidePosition::curve_clearance,true},{GuidePosition::curve_clearance,false},
                                {GuidePosition::inset,true},{GuidePosition::inset,false},
                                {GuidePosition::preferred,true},{GuidePosition::preferred,false},
                                {GuidePosition::centered,true},{GuidePosition::centered,false}};
      for(const auto& guide : guides) {
        if(!motion && (guide.position==GuidePosition::curve_clearance || guide.position==GuidePosition::inset))continue;
        if(!more())break;
        if(guide.overflight && !pedestal)continue;
        std::array<std::vector<Pose>,6> targets;
        try {
          auto proposed=guide_targets(geometry,binding,opening,guide.position);
          if(!proposed)continue;
          targets=std::move(*proposed);
        }
        catch(const std::invalid_argument& error) {
          JointAttempt attempt;attempt.binding=binding;attempt.reason=error.what();
          result.attempts.push_back(std::move(attempt));
          if(replay_first_attempt_only) {
            capture_replay_scenes(result.route);result.reason="OFFLINE_FIRST_ATTEMPT_GUIDE_FAILURE";return result;
          }
          break;
        }
        if(guide.overflight) {
          const auto via=pedestal_overflight(*pedestal,binding.contact,targets[2].front(),targets[3].front());
          if(!via)continue;
          targets[3].insert(targets[3].begin(),*via);
        }
        JointAttempt attempt;attempt.binding=binding;attempt.pedestal_overflight=guide.overflight;
        const double prescreen_start=DeadlineOwner::steady_seconds();
        const double prescreen_checks=check_seconds();
        AcceptedEndpoints accepted;
        const bool endpoints_valid=prescreen_endpoints(owners,targets,start,
            geometry.world_from_container.linear().col(2),guide.overflight,more,alignment_scene,attempt.endpoints,
            motion ? &accepted : nullptr);
        const double prescreen_wall=DeadlineOwner::steady_seconds()-prescreen_start;
        const double prescreen_check_s=check_seconds()-prescreen_checks;
        result.ik_prescreen_s+=prescreen_wall-prescreen_check_s;
        result.online_check_s+=prescreen_check_s;
        if(!endpoints_valid) {
          attempt.reason="ENDPOINT_ATTEMPT_FAILED_NOT_INFEASIBILITY";
          result.attempts.push_back(std::move(attempt));
          if(replay_first_attempt_only) {
            capture_replay_scenes(result.route);result.reason="OFFLINE_FIRST_ATTEMPT_ENDPOINT_FAILURE";return result;
          }
          continue;
        }
        const Pose world_opening=geometry.world_from_container*opening.container_from_opening;
        std::optional<MotionAttempt> comparison;
        if(motion)comparison.emplace(MotionAttempt{motion->external,alignment_scene,accepted,
            {world_opening,opening.lower_uv,opening.upper_uv},binding.contact});
        const auto exit=motion && motion->external ? std::nullopt :
            empty_exit_guide(alignment_scene,world_opening,opening,start,attempt.endpoints.front());
        const double synthesis_checks=check_seconds();
        auto route=generate_route(owners,targets,start,binding.contact.box_from_tool,id,deadline,exit,
                                  comparison ? &*comparison : nullptr);
        const double route_check_s=check_seconds()-synthesis_checks;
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
          result.route=std::move(route);result.selected=binding;
          result.predicted_volume_m3=selection.predicted_volume_m3;result.complete=true;
          result.reason="DRAFT_REQUIRES_PINNED_NATIVE_CERTIFICATE";return result;
        }
        if(replay_first_attempt_only) {
          capture_replay_scenes(route);
          result.route=std::move(route);result.reason="OFFLINE_FIRST_ATTEMPT:"+result.route.reason;return result;
        }
        result.route=std::move(route);
        // Only the carry targets change across guides for this binding. A failed
        // deterministic prefix cannot improve by repeating it with another guide.
        if(result.route.request.legs.size()<3)break;
      }
    }
  }
  result.reason=more()?"NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES":"SEARCH_DEADLINE";return result;
}
}  // namespace luggage_decision_core
