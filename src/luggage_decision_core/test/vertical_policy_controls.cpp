#include "luggage_decision_core/selection_key.hpp"
#include "luggage_decision_core/json_adapter.hpp"
#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/binding_rounds.hpp"
#include "luggage_decision_core/joint_planner.hpp"
#include <json/json.h>
#include <iostream>
#include <sstream>

namespace core=luggage_decision_core;
void require(bool value, const char* reason) { if (!value) throw std::runtime_error(reason); }
bool throws_invalid(const std::function<void()>& body) {
  try { body(); } catch (const std::invalid_argument&) { return true; }
  return false;
}
Json::Value parse_json(const std::string& raw) {
  Json::Value value;std::string errors;
  std::istringstream input(raw);
  Json::CharReaderBuilder reader;
  if (!Json::parseFromStream(reader,input,&value,&errors)) throw std::runtime_error("test json broken");
  return value;
}
const char* adaptive_request=R"({
  "vertical_policy":{"mode":"adaptive","guide_family":"adaptive",
    "max_combined_release_drop_m":0.07,"release_gap_candidates_m":[0.05,0.015,0.01],
    "profiles":[
      {"crossing_above_settled_m":0.01,"entry_above_release_m":0.02,"retreat_above_release_m":0.02},
      {"crossing_above_settled_m":0.005,"entry_above_release_m":0.02,"retreat_above_release_m":0.02}]},
  "policy_digest":"0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"})";

void check_pickup_margin() {
  auto value=parse_json(R"({
    "id":"box","dimensions_wdh":[0.5,0.4,0.25],
    "world_from_pick_box":{"translation":[0,0,1],"quaternion_xyzw":[0,0,0,1]},
    "contacts":[{"offset_box_m":[0,0,0.125],"observation_id":"top",
      "box_from_tool":{"translation":[0,0,0.125],"quaternion_xyzw":[1,0,0,0]},
      "collision_dimensions_wdh":[0.59,0.47,0.257],
      "tool_from_collision_box":{"translation":[0,0,0.1265],"quaternion_xyzw":[1,0,0,0]}}]})");
  auto read=[&] {return core::read_box(value).contacts.at(0).lower_margin_m;};
  require(read()==0.,"legacy has no support authority");
  auto& margin=value["contacts"][0]["lower_margin_m"];
  margin=.005;
  require(read()==.005,"asymmetric lower face");
  for (double invalid : {-.005,.002,.01,0.}) {
    margin=invalid;
    require(throws_invalid(read),"wrong lower face");
  }
  margin=.005;
  value["contacts"][0]["tool_from_collision_box"]["quaternion_xyzw"]=parse_json("[0,1,0,0]");
  require(throws_invalid(read),"foreign collision axes");
}

void check_policy_parse() {
  auto request=parse_json(adaptive_request);
  const auto policy=core::read_vertical_policy(request);
  require(policy.adaptive && policy.max_combined_release_drop_m==.07,"adaptive cap");
  require(policy.guide_family=="adaptive","family");
  require(policy.digest=="0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef","digest echo");
  require(policy.release_gap_candidates_m==std::vector<double>{.05,.015,.01},"gap order preserved");
  require(policy.profiles.size()==2 && policy.profiles[0].crossing_above_settled_m==.01 &&
          policy.profiles[0].entry_above_release_m==.02 && policy.profiles[0].retreat_above_release_m==.02,
          "profile values");
  const auto legacy=core::read_vertical_policy(parse_json("{}"));
  require(!legacy.adaptive && !legacy.max_combined_release_drop_m && legacy.guide_family=="legacy" && legacy.digest.empty() &&
          legacy.release_gap_candidates_m.empty() && legacy.profiles.empty(),"absent field is legacy");
  auto mutate=[&](const std::function<void(Json::Value&)>& change) {
    auto request=parse_json(adaptive_request);change(request);
    return throws_invalid([&]{core::read_vertical_policy(request);});
  };
  auto policy_change=[&](const std::function<void(Json::Value&)>& change) {
    return mutate([&](Json::Value& request){change(request["vertical_policy"]);});
  };
  auto gaps=[&](std::initializer_list<double> values) {
    return policy_change([&](Json::Value& policy) {
      policy["release_gap_candidates_m"]=Json::Value(Json::arrayValue);
      for (double v : values) policy["release_gap_candidates_m"].append(v);
    });
  };
  auto profile_rows=[&](int count,const std::function<void(Json::Value&)>& change) {
    return policy_change([&](Json::Value& policy) {
      policy["profiles"]=Json::Value(Json::arrayValue);
      for (int i=0;i<count;++i) {
        Json::Value row;row["crossing_above_settled_m"]=.01;row["entry_above_release_m"]=.02;
        row["retreat_above_release_m"]=.02;
        change(row);policy["profiles"].append(row);
      }
    });
  };
  auto profile_value=[&](const std::function<void(Json::Value&)>& change) {
    return profile_rows(1,change);
  };
  require(mutate([&](Json::Value& request){request["policy_digest"]="ABCD";}),"digest format");
  require(mutate([&](Json::Value& request){request.removeMember("policy_digest");}),"digest required");
  require(mutate([&](Json::Value& request){request.removeMember("vertical_policy");}),"stray digest rejected");
  require(policy_change([](Json::Value& policy){policy["mode"]="legacy";}),"no legacy mode value");
  require(gaps({.05,.015,.01,.02,.03,.04,.025,.035,.045}),"nine gaps rejected");
  require(policy_change([](auto& v){v.removeMember("max_combined_release_drop_m");}),"missing cap");
  require(policy_change([](auto& v){v["max_combined_release_drop_m"]=0.;}),"invalid cap");
  require(gaps({.05,.05}),"duplicate gap");
  require(gaps({.05,.06}),"gap above 50mm");
  require(gaps({.05,0.}),"non-positive gap");
  require(gaps({.05}) && gaps({.02}),"fixed release rejected");
  require(!gaps({.015,.01}),"adaptive gaps can omit 50mm");
  require(policy_change([](Json::Value& policy){
      policy["release_gap_candidates_m"]=Json::Value(Json::arrayValue);}),"empty gaps");
  require(profile_rows(17,[](Json::Value&){}),"seventeen profiles");
  require(profile_value([](Json::Value& row){row["entry_above_release_m"]=.015;}),"entry below 20mm");
  require(profile_value([](Json::Value& row){row["retreat_above_release_m"]=.015;}),"retreat below 20mm");
  require(profile_value([](Json::Value& row){row["crossing_above_settled_m"]=0.;}),
          "crossing must be positive");
  require(policy_change([](Json::Value& policy){policy["profiles"]=Json::Value(Json::arrayValue);}),
          "empty profiles");
  require(policy_change([](Json::Value& policy){policy["unknown_field"]=1;}),"unknown policy field");
  require(profile_value([](Json::Value& row){row["name"]="x";}),"unknown profile field");
  require(policy_change([](Json::Value& policy){policy["guide_family"]="deep";}),"unknown family");
}
core::SceneGeometry admission_scene() {
  core::SceneGeometry scene;
  scene.identity="controls";scene.hull={{0.,0.,0.},{1.,1.,1.}};
  auto& support=scene.supports.emplace_back(
      core::SupportPatch{{{.35,.35,0.},{.65,.65,.1}},.1,true,"support"});
  support.measured_direction=core::DirectionEvidence{0.,"body_slope",.01,.9};
  scene.placed.push_back({"block",{{.4,.4,.32},{.6,.6,.45}},std::nullopt});
  return scene;
}
core::Placement admission_placement() {
  core::Placement p;p.box_id="box";
  p.envelope={{.4,.4,.1},{.6,.6,.3}};
  p.container_from_box.translation()=core::Vector3(.5,.5,.2);
  return p;
}
void check_gap_admission() {
  auto scene=admission_scene();
  auto placement=admission_placement();
  core::Box box;box.id="box";box.dimensions_wdh={.2,.2,.2};
  box.bearing_direction=core::DirectionEvidence{core::pi,"body_slope",.01,.9};
  core::Contact contact;contact.observation_id="c0";
  contact.offset_box_m={0.,0.,.1};contact.contact_point_tool_m={0.,0.,.1};
  box.contacts.push_back(contact);
  // The placed block sits between the settled top and the 50 mm release top,
  // so only the 10 mm release clears it.
  placement.admissible_gaps_m={.05,.01};
  require(core::PlacementRegions().admit(scene,box,placement),"10mm must admit");
  require(placement.admissible_gaps_m.size()==1 &&
          std::abs(placement.admissible_gaps_m.front()-.01)<1e-12,"only the clearing gap survives");
  auto blocked=admission_placement();
  blocked.admissible_gaps_m={.05,.02};
  auto taller=admission_scene();
  taller.placed.front().bounds={{.4,.4,.3005},{.6,.6,.36}};
  require(!core::PlacementRegions().admit(taller,box,blocked),"empty gap set rejects");
  const core::PlacementBatch batch=
      core::PlacementRegions().generate(scene,box,64,[]{return true;},{.05,.01});
  require(!batch.placements.empty(),"generate admits through the clearing gap");
  for (const auto& kept : batch.placements)
    require(kept.admissible_gaps_m==std::vector<double>{.01},"every survivor carries only the 10mm gap");
  const core::PlacementBatch legacy_batch=core::PlacementRegions().generate(scene,box,64,[]{return true;});
  for (const auto& kept : legacy_batch.placements)
    require(kept.admissible_gaps_m.empty(),"legacy generate leaves no gap set");
  auto legacy_scene=admission_scene();
  auto legacy_placement=admission_placement();
  require(!core::PlacementRegions().admit(legacy_scene,box,legacy_placement),"legacy 50mm still rejects");
  require(legacy_placement.admissible_gaps_m.empty(),"legacy admit leaves no gap set");
}
void check_binding_gap() {
  auto scene=admission_scene();
  scene.release_reach=core::WristReach{core::Vector3(.5,.5,0.),core::Vector3::Zero(),.23};
  core::Box box;box.id="box";box.dimensions_wdh={.2,.2,.2};
  core::Contact contact;contact.observation_id="c0";
  contact.offset_box_m={0.,0.,.1};contact.contact_point_tool_m={0.,0.,.1};
  box.contacts.push_back(contact);
  auto placement=admission_placement();
  auto lifted=core::bind_grasps(scene,box,placement,32,.01);
  require(lifted.size()==1 && lifted.front().release_gap_m==.01,"gap recorded on binding");
  require(lifted.front().world_from_release_tool.matrix()==
          (scene.world_from_container*placement.container_from_box*core::Pose::Identity()).matrix(),
          "binding keeps the settled release pose");
  require(core::bind_grasps(scene,box,placement,32).empty(),"default stays the legacy 50mm check");
  auto placement_2=admission_placement();
  placement_2.admissible_gaps_m={.05,.01};
  require(core::bind_grasps(scene,box,placement_2,32,.05).empty() &&
          !core::bind_grasps(scene,box,placement_2,32,.01).empty(),"reach checked at each gap");
}
void check_binding_rounds() {
  auto scene=admission_scene();
  scene.release_reach=std::nullopt;
  core::Box box_a;box_a.id="a";box_a.pickup_object_id="shared";box_a.dimensions_wdh={.2,.2,.2};
  core::Box box_b;box_b.id="b";box_b.pickup_object_id="shared";box_b.dimensions_wdh={.2,.2,.2};
  core::Contact first;first.observation_id="c0";
  first.offset_box_m={0.,0.,.1};first.contact_point_tool_m={0.,0.,.1};
  core::Contact second=first;second.observation_id="c1";
  second.box_from_tool.translation().x()=.01;
  second.offset_box_m={.01,0.,.1};
  box_a.contacts={first,second};box_b.contacts={first,second};
  core::Selection selection_a,selection_b;
  selection_a.first.placement=admission_placement();selection_a.first.placement.box_id="a";
  selection_a.first.placement.admissible_gaps_m={.05,.01};
  selection_a.first.world_from_release_tool=scene.world_from_container*
      selection_a.first.placement.container_from_box*core::Pose::Identity();
  selection_a.first.release_gap_m=.05;
  selection_b.first.placement=admission_placement();selection_b.first.placement.box_id="b";
  selection_b.first.placement.container_from_box.translation().y()+=.3;
  selection_b.first.placement.envelope.lower.y()+=.3;selection_b.first.placement.envelope.upper.y()+=.3;
  selection_b.first.placement.admissible_gaps_m={.05,.01};
  selection_b.first.world_from_release_tool=scene.world_from_container*
      selection_b.first.placement.container_from_box*core::Pose::Identity();
  selection_b.first.release_gap_m=.05;
  core::VerticalPolicy policy;policy.adaptive=true;
  policy.release_gap_candidates_m={.05,.01};
  const auto rounds=core::binding_rounds(scene,{box_a,box_b},{selection_a,selection_b},[]{return true;},policy);
  require(rounds.size()==2,"two contact ranks");
  const auto& round=rounds.front();
  require(round.size()==4,"every placement and gap in round zero");
  require(round[0].binding.release_gap_m==.05 && round[0].binding.placement.box_id=="a",
          "compatible gap keeps the first slot");
  require(round[1].binding.release_gap_m==.01 && round[1].binding.placement.box_id=="b",
          "rotation reaches the second gap inside round zero");
  require(round[2].binding.release_gap_m==.01 && round[2].binding.placement.box_id=="a",
          "no gap starved within a round");
  require(round[3].binding.release_gap_m==.05 && round[3].binding.placement.box_id=="b","rotation covers all pairs");
  require(rounds.back().front().binding.release_gap_m==.05,"second contact rank");
  const auto legacy_rounds=core::binding_rounds(scene,{box_a,box_b},{selection_a,selection_b},[]{return true;});
  require(legacy_rounds.size()==2 && legacy_rounds.front().size()==2 &&
          legacy_rounds.front()[0].binding.release_gap_m==.05,"legacy keeps one gap per placement");
  require(core::binding_rounds(scene,{box_a,box_b},{selection_a,selection_b},[]{return false;},policy).empty(),
          "deadline stops rounds");
  // Only the smaller gap clears the block for contact zero. The two
  // identical survivors must retain their own indices across both ranks.
  auto filtered=box_a;
  filtered.contacts={first,second,second};
  filtered.contacts[0].collision_dimensions_wdh=box_a.dimensions_wdh;
  const auto indexed=core::binding_rounds(scene,{box_b,filtered},{selection_a},[]{return true;},policy);
  require(indexed.size()==3 && indexed[0][0].box_index==1 &&
          indexed[0][0].binding.contact.contact_index==1 && indexed[0][1].binding.contact.contact_index==0 &&
          indexed[1][0].binding.contact.contact_index==2 && indexed[1][1].binding.contact.contact_index==1,
          "original contact index survives gap filtering and duplicate values");
  auto twin=selection_a.first;twin.placement.box_id="b";twin.release_gap_m=.01;
  require(!core::identical_motion(box_a,selection_a.first,box_b,twin),"different gaps never share motion");
  twin.release_gap_m=.05;
  require(core::identical_motion(box_a,selection_a.first,box_b,twin),"identical bindings share motion");
}
void check_guide_targets() {
  core::SceneGeometry scene;scene.world_from_container=core::Pose::Identity();
  core::Binding binding;
  binding.world_from_pick_tool=core::Pose::Identity();
  binding.world_from_release_tool.translation()=core::Vector3(0.,0.,1.0);
  binding.release_gap_m=.01;
  binding.contact.collision_dimensions_wdh={.3,.2,.2};
  core::Opening opening;
  opening.container_from_opening.translation()=core::Vector3(0.,0.,1.0);
  opening.lower_uv={-.5,-.5};opening.upper_uv={.5,.5};
  const core::Vector3 up=core::Vector3::UnitZ();
  auto adaptive=core::guide_targets(scene,binding,opening,core::GuidePosition::preferred,{.02,.02,0.});
  require(adaptive.has_value(),"adaptive guide builds");
  require(((*adaptive)[4].front().translation()-binding.world_from_release_tool.translation()
           -(.01*up)).norm()<1e-12,"release target at the chosen gap");
  require(((*adaptive)[3].back().translation()-(*adaptive)[4].front().translation()
           -(.02*up)).norm()<1e-12,"entry above the actual release");
  require(((*adaptive)[5].front().translation()-(*adaptive)[4].front().translation()
           -(.02*up)).norm()<1e-12,"retreat above the actual release");
  require(std::abs((*adaptive)[3].front().translation().z()-(1.0+.01))<1e-12,
          "crossing gate at the settled offset");
  binding.release_gap_m=.05;
  auto legacy=core::guide_targets(scene,binding,opening,core::GuidePosition::preferred,{});
  require(legacy.has_value(),"legacy guide builds");
  const auto release_z=(*legacy)[4].front().translation().z();
  require(std::abs((*legacy)[3].back().translation().z()-release_z-.15)<1e-12,
          "default guide keeps 150 mm entry");
  require(std::abs((*legacy)[3].front().translation().z()-release_z-.15)<1e-12,
          "default guide keeps 150 mm crossing");
  require(std::abs((*legacy)[5].front().translation().z()-release_z-.25)<1e-12,
          "default guide keeps 250 mm retreat");
  require(((*legacy)[4].front().translation()-binding.world_from_release_tool.translation()
           -(.05*up)).norm()<1e-12,"legacy release stays settled+50mm");
}
void check_lateral_clearance() {
  core::SceneGeometry scene;
  core::Binding binding;
  binding.release_gap_m=.01;
  binding.contact.collision_dimensions_wdh={.3,.2,.2};
  core::Opening opening;
  opening.lower_uv={-.5,-.10};opening.upper_uv={.5,.12};
  using Position=core::GuidePosition;
  auto guide=[&](Position position,double crossing=0.) {
    return core::guide_targets(scene,binding,opening,position,{.02,.02,crossing,true});
  };
  for(double side : {-1.,1.}) {
    for(double u : {.387,.41}) {
      binding.world_from_release_tool.translation().y()=side*u;
      const auto nominal=guide(Position::preferred),shifted=guide(Position::curve_clearance);
      require(nominal && shifted && !guide(Position::inset),"one lateral shift under low lintel");
      for(std::size_t i=0;i<3;++i) {
        const auto& gate=(*shifted)[3][i].translation();
        require(std::abs(gate.y()-side*.35)<1e-12 && gate.z()==.01 &&
                gate.x()==(*nominal)[3][i].translation().x(),"50mm lateral margin preserves V and depth");
      }
      require((*nominal)[3].back().matrix()==(*shifted)[3].back().matrix(),"entry stays fixed");
    }
  }
  binding.world_from_release_tool.translation().y()=0.;
  require(!guide(Position::curve_clearance) && !guide(Position::inset),"no duplicate centered guide");
  require(!guide(Position::preferred,.02),"equal entry and crossing cannot clamp a requested height");
  opening.lower_uv.x()=-.13;opening.upper_uv.x()=.13;
  binding.world_from_release_tool.translation().y()=.1;
  const auto inset=guide(Position::inset);
  require(!guide(Position::curve_clearance) && inset &&
          std::abs((*inset)[3][1].translation().y()-.028)<1e-12,"narrow door gets 2mm inset");
  binding.world_from_release_tool.translation().y()=.02;
  require(!guide(Position::inset),"no inward shift without improvement");
}
void check_observed_support_order() {
  core::Selection bridge, supported;
  bridge.first.placement.support_ratio=.88;
  bridge.entrance_volume_m3=.01;
  supported.first.placement.support_ratio=1.;
  supported.entrance_volume_m3=.02;
  require(core::selection_key(bridge)<core::selection_key(supported),"legacy entrance preference");
  auto key=[](const core::Selection& s){return core::selection_key(s,0.,false,false,true);};
  require(key(supported)<key(bridge),"prefer fuller support before entrance volume");
  supported.first.placement.support_ratio=.88;
  require(key(bridge)<key(supported),"same support keeps existing order");
  supported.first.placement.support_ratio=1.;
  supported.peak_z_container=1.;
  require(key(bridge)<key(supported),"do not trade a lower stack for support");
}
void check_support_margin() {
  auto key=[](const core::Selection& s,bool low) {
    return core::selection_key(s,1.,false,false,true,0.,0,false,true,low);
  };
  core::Selection edge, interior;
  edge.first.placement.support_ratio=.61;
  interior.first.placement.support_ratio=.74;
  edge.first.placement.envelope.lower.z()=interior.first.placement.envelope.lower.z()=.5;
  edge.exposed_support_proxy_m2=.88;
  interior.exposed_support_proxy_m2=.44;
  require(key(interior,false)<key(edge,true),"support margin precedes exposed area");
  require(key(edge,false)<key(interior,false),"same margin class preserves exposed area order");
  edge.exposed_support_proxy_m2=interior.exposed_support_proxy_m2;
  interior.peak_z_container=.8;
  require(key(interior,false)<key(edge,true),"support margin precedes peak height");
  edge.first.placement.envelope.lower.z()=.4;
  require(key(edge,true)<key(interior,false),"lower support height remains primary");
  interior.predicted_volume_m3=.1;
  require(key(interior,false)<key(edge,true),"predicted volume remains first");

  auto rank=[](double z, double length, double supported,bool lanes=false) {
    core::SceneGeometry scene;
    scene.hull={{0.,0.,0.},{length,.25,1.}};
    scene.identity="partial";
    scene.min_support_ratio=.6;
    scene.supports.push_back({{{0.,0.,z},{supported,.25,z}},z,true,"measured"});
    scene.supports.back().measured_direction=core::DirectionEvidence{0.,"body_slope",.01,.9};
    scene.supports.push_back({{{supported,0.,z},{length,.25,z}},z,true,"known"});
    scene.supports.back().non_bearing=true;
    core::Box box;
    box.id="upper";
    box.dimensions_wdh={.5,.25,.125};
    box.bearing_direction=core::DirectionEvidence{core::pi,"body_slope",.01,.9};
    core::Contact contact;
    contact.observation_id="centre";
    contact.offset_box_m={0.,0.,.0625};
    contact.box_from_tool.translation()=contact.offset_box_m;
    box.contacts.push_back(contact);
    core::SearchConfig config;
    config.vertical=core::read_vertical_policy(parse_json(adaptive_request));
    if (lanes) {
      scene.release_reach=core::WristReach{{0.,0.,0.},{0.,0.,0.},2.};
      config.placements_per_box=1;
    }
    return core::select_lookahead(scene,{box},config,[]{return true;});
  };
  auto ratio=[](const core::Selection& s){return s.first.placement.support_ratio;};
  const auto stack=rank(.5,.622,.427);
  require(!stack.empty() && std::abs(ratio(stack.front())-.85)<1e-9 &&
          std::any_of(stack.begin(),stack.end(),[&](const auto& s){return std::abs(ratio(s)-.61)<1e-9;}),
          "raised margin precedes depth and keeps the deeper overhang");
  const auto fallback=rank(.5,.5,.305);
  require(fallback.size()==1 && std::abs(ratio(fallback.front())-.61)<1e-9,
          "the sole legal overhang remains selectable");
  const auto floor=rank(0.,.622,.427);
  require(!floor.empty() && std::abs(ratio(floor.front())-.61)<1e-9,
          "floor remains deep first");
  // The 61% edge and 85.4% interior are 122 mm apart in one 125 mm
  // depth interval. Even a single slot must see the later admission.
  const auto lane=rank(.5,.622,.427,true);
  require(lane.size()==1 && std::abs(ratio(lane.front())-.854)<1e-9,
          "a weak lane edge cannot hide the stronger interior");
  const auto only=rank(.5,.5,.305,true);
  require(only.size()==1 && std::abs(ratio(only.front())-.61)<1e-9,
          "a marginal lane with no alternative remains legal");
  const auto floor_lane=rank(0.,.622,.427,true);
  require(floor_lane.size()==1 && std::abs(ratio(floor_lane.front())-.61)<1e-9,
          "wrist-reachable floor lanes keep their deepest pose");
}
void check_remaining_space() {
  core::SceneGeometry scene;
  auto make=[](double y, double z) {
    core::Placement p;
    p.envelope={{0.,y,z},{.5,y+.25,z+.25}};
    p.support_ratio=1.;
    return p;
  };
  for (double z : {0.,.73}) {
    for (double sign : {-1.,1.}) {
      auto position=[&](double y) {return make(sign>0 ? y : -y-.25,z);};
      auto edge=position(0.), center=position(.25), far=position(.5);
      core::PlacementBatch batch;
      batch.placements={edge,center,far,position(.375),far,make(.9,z+.25)};
      // Two .25 wide alternatives. Duplicates and unrelated layers add nothing.
      require(std::abs(core::remaining_footprints(scene,center,batch)-2.)<1e-9,"deduplicate footprints");
      batch.placements.push_back(position(.125));
      batch.placements.push_back(position(.875));
      const double left=core::remaining_footprints(scene,edge,batch);
      require(std::abs(left-3.)<1e-9,"overlapping alternatives count once");
      core::Selection a,b;
      a.first.placement=edge; b.first.placement=center;
      a.first.placement.support_ratio=.94;
      require(core::selection_key(a,0.,false,false,true,left) <
              core::selection_key(b,0.,false,false,true,2.),"room can break the support preference");
      require(core::selection_key(b,0.,false,false,true,left) <
              core::selection_key(a,0.,false,false,true,left),"equal room keeps stronger support");
      a.peak_z_container=1.;
      require(core::selection_key(b,0.,false,false,true,0.) <
              core::selection_key(a,0.,false,false,true,left),"never buy room with peak height");
    }
  }
  scene.surface_pitch_m=.1;
  scene.surface_origin_xy.setZero();
  core::PlacementBatch batch;
  batch.placements={make(.25,0.)};
  require(core::remaining_footprints(scene,make(0.,0.),batch)==0.,"exclude touched surface cells");
}
// An arriving box is all that Prepare knows. Test the actual search from an
// empty and an elevated layer with a measured obstruction on either side.
void check_observed_layouts() {
  for (const double z:{0.,.5}) for (const int direction:{-1,1}) {
    core::SceneGeometry scene;
    scene.hull={{0.,-1.,0.},{.5,1.,1.25}};
    scene.identity="observed";
    scene.surface_pitch_m=.0625;
    scene.min_support_ratio=.6;
    auto strip=[&](double y) {
      return core::Bounds{{0.,y,z},{.5,y+.25,z}};
    };
    for (int i=-4; i<4; ++i) {
      auto& patch=scene.supports.emplace_back(
          core::SupportPatch{strip(i*.25),z,true,"measured"});
      patch.measured_direction=core::DirectionEvidence{0.,"body_slope",.01,.9};
    }
    const double wall=direction>0 ? -1. : -.5;
    scene.blocked.push_back({{0.,wall,z},{.5,wall+1.5,1.25}});
    core::Box box;
    box.id="test";box.dimensions_wdh={.5,.25,.125};
    box.bearing_direction=core::DirectionEvidence{core::pi,"body_slope",.01,.9};
    box.world_from_pick_box.translation()=core::Vector3(.25,direction*.75,z+.0625);
    core::Contact contact;contact.observation_id="centre";
    contact.offset_box_m={0.,0.,.0625};
    contact.box_from_tool.translation()=contact.offset_box_m;
    box.contacts.push_back(contact);
    core::SearchConfig config;
    config.vertical=core::read_vertical_policy(parse_json(adaptive_request));
    for (int arrival=0; arrival<2; ++arrival) {
      box.id=std::to_string(arrival);
      const auto ranked=core::select_lookahead(scene,{box},config,[]{return true;});
      require(!ranked.empty(),"valid unblocked strips remain");
      const auto& selection=ranked.front();
      const auto& p=selection.first.placement;
      require(selection.predicted_count==1 && selection.predicted_volume_m3==box.dimensions_wdh.prod(),
              "space proxy cannot invent another arrival");
      require(p.container_from_box.translation().y()*direction>.5,"mirror obstruction changes side");
      require(p.envelope.lower.z()==z && p.support_ratio==1.,"retain the lower level");
      core::forecast_placement(scene,selection.first);
    }
  }
}
int main() {
  try {
    check_remaining_space();
    check_observed_layouts();
    check_observed_support_order();
    check_support_margin();
    check_pickup_margin();
    check_policy_parse();
    check_gap_admission();
    check_binding_gap();
    check_binding_rounds();
    check_guide_targets();
    check_lateral_clearance();
    std::cout<<"{\"pass\":true,\"controls\":[\"pickup_margin\",\"vertical_policy_parse\",\"gap_admission\","
        "\"binding_gap\",\"observed_support_order\",\"remaining_space\",\"mirrored_layouts\",\"binding_round_rotation\",\"guide_targets\"]}"<<std::endl;
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
