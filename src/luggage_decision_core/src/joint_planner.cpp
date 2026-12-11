#include "luggage_decision_core/joint_planner.hpp"
#include <algorithm>

namespace luggage_decision_core {
namespace {
std::array<std::vector<Pose>,6> guide_targets(const SceneGeometry& geometry,const Binding& binding,
                                            const Opening& opening,bool centered) {
  std::array<std::vector<Pose>,6> targets;
  const auto& pick=binding.world_from_pick_tool;
  Pose approach=pick;approach.translation()-=.25*pick.linear().col(2);
  Pose lift=pick;lift.translation()-=.35*pick.linear().col(2);
  Pose release=binding.world_from_release_tool;
  const Vector3 up=geometry.world_from_container.linear().col(2);
  release.translation()+=.05*up;
  Pose entry=release;entry.translation()+=.15*up;
  Pose retreat=release;retreat.translation()+=.25*up;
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
  if(centered)uv=(low+high)*.5;
  const double outside=-std::max(0.,maximum.x())-.02;
  const double inside=-std::min(0.,minimum.x())+.02;
  for(double n : {outside,0.,inside}) {
    Pose target=entry;target.translation()=world_opening*Vector3(n,uv.x(),uv.y());targets[3].push_back(target);
  }
  targets[3].push_back(entry);return targets;
}
}
JointDraft decide(const SceneOwner& base,const SceneGeometry& geometry,const std::vector<Box>& boxes,
                  const Opening& opening,const Joints& start,const std::string& id,DeadlineOwner& deadline) {
  require_pose(opening.container_from_opening);
  if(!opening.lower_uv.allFinite() || !opening.upper_uv.allFinite() ||
     (opening.lower_uv.array()>=opening.upper_uv.array()).any()) throw std::invalid_argument("OPENING_BOUNDS");
  auto more=[&]{return deadline.search_allowed();};
  JointDraft result;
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
      for(bool centered : {false,true}) {
        if(!more())break;
        std::array<std::vector<Pose>,6> targets;
        try {targets=guide_targets(geometry,binding,opening,centered);}
        catch(const std::invalid_argument& error) {
          result.attempts.push_back({binding,error.what(),0});break;
        }
        auto route=generate_route(owners,targets,start,binding.contact.box_from_tool,id,deadline);
        result.attempts.push_back({binding,route.reason,route.request.legs.size()});
        if(route.complete) {
          result.route=std::move(route);result.selected=binding;
          result.predicted_volume_m3=selection.predicted_volume_m3;result.complete=true;
          result.reason="DRAFT_REQUIRES_PINNED_NATIVE_CERTIFICATE";return result;
        }
        result.route=std::move(route);
      }
    }
  }
  result.reason=more()?"NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES":"SEARCH_DEADLINE";return result;
}
}  // namespace luggage_decision_core
