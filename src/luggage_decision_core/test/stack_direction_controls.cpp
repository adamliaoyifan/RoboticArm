#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/json_adapter.hpp"
#include <json/json.h>
#include <cmath>
#include <functional>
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

// Floor at 0.53; one retained box (nominal bounds) occupies the near-left
// corner with its bearing surface measured at 0.78.
core::SceneGeometry stack_scene() {
  core::SceneGeometry scene;
  scene.hull={core::Vector3(-.745,-.985,.53),core::Vector3(.745,.985,1.19)};
  scene.identity="synthetic-stack";
  scene.surface_pitch_m=.02;
  scene.surface_origin_xy={-.745,-.985};
  scene.min_support_ratio=1.;
  scene.hull_margin_m=.02;
  scene.supports.push_back({{{-.745,-.985,.53},{.745,.985,.53}},.53,true,"floor-evidence"});
  scene.placed.push_back({"lower",{core::Vector3(-.65,-.75,.53),core::Vector3(-.15,-.35,.78)},
                          std::nullopt});
  return scene;
}

core::SupportPatch& add_bearing(core::SceneGeometry& scene,const core::Bounds& bounds) {
  scene.supports.push_back({bounds,.78,true,"measured-top"});
  return scene.supports.back();
}

core::Box carrying_box() {
  core::Box box;box.id="upper";box.dimensions_wdh={.5,.4,.25};
  return box;
}

// Placement centred on the lower box's top, bottom at the measured 0.78.
core::Placement raised_placement(double yaw_deg=0.) {
  core::Placement p;p.box_id="upper";p.directed_yaw_deg=int(yaw_deg);
  const double size_x=.5,size_y=.4;
  const int k=int(yaw_deg)/90;
  const double c[4]={1.,0.,-1.,0.},s[4]={0.,1.,0.,-1.};
  p.container_from_box.linear()<<c[k],-s[k],0.,s[k],c[k],0.,0.,0.,1.;
  const double x=-.4,y=-.55;
  p.container_from_box.translation()=core::Vector3(x,y,.78+.125);
  const double ex=(yaw_deg==90 || yaw_deg==270)?size_y:size_x;
  const double ey=(yaw_deg==90 || yaw_deg==270)?size_x:size_y;
  p.envelope={core::Vector3(x-ex/2.,y-ey/2.,.78),
              core::Vector3(x+ex/2.,y+ey/2.,.78+.25)};
  return p;
}

core::DirectionEvidence direction(double yaw,double uncertainty=0.02) {
  return core::DirectionEvidence{yaw,"body_slope",uncertainty,.9};
}

void check_unmeasured_raised_stacking_refused() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}});
  auto box=carrying_box();
  auto placement=raised_placement();
  require(!core::PlacementRegions().admit(scene,box,placement),
          "undirected stacking of two bodies is refused, never silent");
  require(!placement.stack_alternated,"refusal never claims alternation");
}

void check_anti_parallel_admits_and_flags() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.);
  auto box=carrying_box();
  box.bearing_direction=direction(core::pi-0.01);
  auto placement=raised_placement();
  require(core::PlacementRegions().admit(scene,box,placement),
          "measured anti-parallel alternation admits");
  require(placement.stack_alternated,"passing alternation is observable");
}

void check_parallel_rejects() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.);
  auto box=carrying_box();
  box.bearing_direction=direction(0.01);
  auto parallel=raised_placement();
  require(!core::PlacementRegions().admit(scene,box,parallel),
          "measured same-direction stacking is refused");
}

void check_outside_uncertainty_rejects() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.,0.02);
  auto box=carrying_box();
  box.bearing_direction=direction(core::pi-0.2,0.02);
  auto off=raised_placement();
  require(!core::PlacementRegions().admit(scene,box,off),
          "0.2 rad off anti-parallel exceeds the combined measured uncertainty");
}

void check_missing_carried_direction_rejects() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.);
  auto box=carrying_box();
  auto uncarried=raised_placement();
  require(!core::PlacementRegions().admit(scene,box,uncarried),
          "a measured bearing requires the carried box's own measurement");
}

void check_mixed_support_rejects() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.4,-.35,.78}}).measured_direction=direction(0.);
  scene.supports.push_back({{{-.4,-.75,.78},{.1,-.35,.78}},.78,true,"unmeasured-top"});
  auto box=carrying_box();
  box.bearing_direction=direction(core::pi-0.01);
  auto mixed=raised_placement();
  require(!core::PlacementRegions().admit(scene,box,mixed),
          "one unmeasured contact patch makes the whole bearing indeterminate");
}

void check_all_patches_alternating_admit() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.4,-.35,.78}}).measured_direction=direction(0.);
  add_bearing(scene,{{-.4,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.);
  auto box=carrying_box();
  box.bearing_direction=direction(core::pi-0.01);
  auto placement=raised_placement();
  require(core::PlacementRegions().admit(scene,box,placement),
          "every measured contact patch anti-parallel admits");
  require(placement.stack_alternated,
          "flag set across multi-patch support");
}

void check_wrap_near_pi() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(1.6);
  auto box=carrying_box();
  box.bearing_direction=direction(-1.55);
  auto placement=raised_placement();
  require(core::PlacementRegions().admit(scene,box,placement),
          "anti-parallel across the -pi/pi wrap admits");
}

void check_cross_yaw_rejects() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.);
  auto box=carrying_box();
  box.bearing_direction=direction(core::pi-0.01);
  auto crossed=raised_placement(90.);
  require(!core::PlacementRegions().admit(scene,box,crossed),
          "crossed orientation is not measured alternation");
}

void check_floor_unaffected_by_raised_evidence() {
  auto scene=stack_scene();
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.);
  auto box=carrying_box();
  core::Placement floor;floor.box_id="upper";floor.directed_yaw_deg=0;
  floor.container_from_box.translation()=core::Vector3(.3,.3,.53+.125);
  floor.envelope={core::Vector3(.05,.1,.53),core::Vector3(.55,.5,.53+.25)};
  require(core::PlacementRegions().admit(scene,box,floor),
          "floor contact ignores raised measured bearings");
  require(!floor.stack_alternated,"floor placement never claims alternation");
}

void check_forecast_stamps_carried_direction() {
  auto wrap=[](double a) {
    a=std::fmod(a+core::pi,2.*core::pi);
    if (a<0.) a+=2.*core::pi;
    return a-core::pi;
  };
  auto scene=stack_scene();
  core::Box box=carrying_box();
  box.bearing_direction=direction(core::pi-0.01);
  core::Binding binding;
  binding.placement=raised_placement();
  core::Contact contact;contact.observation_id="c0";
  binding.contact=contact;
  auto forecast=scene;
  core::forecast_placement(forecast,binding,box.bearing_direction);
  bool stamped=false;
  for (const auto& patch : forecast.supports)
    if (patch.authority=="hypothetical:upper" && patch.measured_direction &&
        patch.measured_direction->yaw_rad==core::pi-0.01 &&
        patch.measured_direction->confidence==0. && !patch.observed) stamped=true;
  require(stamped,"forecast keeps the carried direction on the next bearing");
  // A rotated placement turns the patch direction with it (container frame).
  auto rotated=scene;
  core::Binding turned;
  turned.placement=raised_placement(90.);
  turned.placement.box_id="upper";
  turned.contact=contact;
  core::forecast_placement(rotated,turned,box.bearing_direction);
  for (const auto& patch : rotated.supports)
    if (patch.authority=="hypothetical:upper" && patch.measured_direction)
      require(patch.measured_direction->yaw_rad==wrap(core::pi/2.+(core::pi-0.01)),
              "patch direction carries the placement yaw");
  auto unmeasured=scene;
  core::forecast_placement(unmeasured,binding);
  for (const auto& patch : unmeasured.supports)
    if (patch.authority=="hypothetical:upper")
      require(!patch.measured_direction,"absent evidence leaves the bearing unmeasured");
}

void check_continuous_forecast_and_layers() {
  auto scene=stack_scene();
  scene.support_policy=core::continuous_support;
  scene.elevation_evidence_digest=std::string(64,'b');
  scene.hull.upper.z()=1.6;
  scene.supports.clear();
  core::Binding binding;
  binding.placement=raised_placement();
  binding.placement.layer_id=1;
  core::forecast_placement(scene,binding,direction(core::pi));
  require(scene.supports.size()==1,"one forecast top");
  const auto& top=scene.supports.front();
  require(top.predicted && !top.observed && !top.measured_direction && !top.physical,
          "forecast cannot inherit measured direction or a physical plane");
  auto box=carrying_box();
  box.bearing_direction=direction(0.);
  auto next=raised_placement();
  next.envelope.lower.z()+=.25;
  next.envelope.upper.z()+=.25;
  next.container_from_box.translation().z()+=.25;
  require(!core::PlacementRegions().admit(scene,box,next),"forecast cannot authorize a stack");

  auto other=binding.placement;
  other.envelope.lower.x()+=.8;
  other.envelope.upper.x()+=.8;
  core::PlacementBatch alternatives;
  alternatives.placements.push_back(other);
  require(core::remaining_footprints(scene,binding.placement,alternatives)>.99,
          "same physical layer counts");
  alternatives.placements.front().layer_id=2;
  require(core::remaining_footprints(scene,binding.placement,alternatives)==0.,
          "different physical layers at one collision altitude stay distinct");
}

void check_json_adapter() {
  const char* geometry=R"({
    "identity":"wire","frame":"container_absolute",
    "world_from_container":{"translation":[0.,0.,0.],"quaternion_xyzw":[0.,0.,0.,1.]},
    "hull":{"lower":[-0.745,-0.985,0.53],"upper":[0.745,0.985,1.19]},
    "hull_planes":[],"placed":[],"blocked":[],
    "supports":[
      {"lower":[-0.65,-0.75,0.78],"upper":[-0.15,-0.35,0.78],"z_container":0.78,
       "observed":true,"authority":"measured-top",
       "measured_direction":{"yaw_rad":1.5,"kind":"body_slope",
                             "uncertainty_rad":0.02,"confidence":0.9}}
    ]})";
  const auto scene=core::read_geometry(parse_json(geometry));
  require(scene.supports.front().measured_direction &&
          scene.supports.front().measured_direction->kind=="body_slope",
          "patch direction parses");
  const char* box_wire=R"({
    "id":"upper","pickup_object_id":"upper",
    "dimensions_wdh":[0.5,0.4,0.25],
    "world_from_pick_box":{"translation":[-1.,0.,0.8],"quaternion_xyzw":[0.,0.,0.,1.]},
    "contacts":[],
    "bearing_direction":{"yaw_rad":-1.5,"kind":"wheel_ends",
                         "uncertainty_rad":0.05,"confidence":0.8}})";
  const auto box=core::read_box(parse_json(box_wire));
  require(box.bearing_direction && box.bearing_direction->kind=="wheel_ends",
          "box direction parses");
  // Fail-closed wire validation.
  auto bad=[&](std::string patch) {
    auto document=parse_json(geometry);
    document["supports"][0]["measured_direction"]=parse_json(patch);
    return throws_invalid([&]{core::read_geometry(document);});
  };
  require(bad(R"({"yaw_rad":0.,"kind":"top_axis","uncertainty_rad":0.01,"confidence":1.})"),
          "a rectangle symmetry angle is not measured evidence");
  require(bad(R"({"yaw_rad":-4.,"kind":"body_slope","uncertainty_rad":0.01,"confidence":1.})"),
          "yaw outside (-pi,pi] refuses");
  require(bad(R"({"yaw_rad":0.,"kind":"body_slope","uncertainty_rad":-0.01,"confidence":1.})"),
          "negative uncertainty refuses");
  require(bad(R"({"yaw_rad":0.,"kind":"body_slope","uncertainty_rad":2.,"confidence":1.})"),
          "uncertainty at or above pi/2 refuses");
  require(bad(R"({"yaw_rad":0.,"kind":"body_slope","uncertainty_rad":0.01,"confidence":1.5})"),
          "confidence above one refuses");
  auto bad_box=parse_json(box_wire);
  bad_box["bearing_direction"]["kind"]="top_axis";
  require(throws_invalid([&]{core::read_box(bad_box);}),
          "unknown carried kind refuses");
}

void check_full_contact_still_checks_volume() {
  auto scene=stack_scene();
  auto box=carrying_box();
  box.bearing_direction=direction(core::pi);
  add_bearing(scene,{{-.65,-.75,.78},{-.15,-.35,.78}}).measured_direction=direction(0.);
  auto p=raised_placement();
  auto admits=[&] {
    p.admissible_gaps_m={.005,.015,.05};
    return core::PlacementRegions().admit(scene,box,p);
  };
  require(admits() && p.support_ratio==1. && p.stack_alternated,"full measured contact");
  auto& lower=scene.placed.front();
  lower.bounds.upper.z()=.79;
  require(!admits(),"full support cannot waive 10 mm retained penetration");
  lower.bounds.upper.z()=.78;
  core::Pose pose=core::Pose::Identity();
  pose.translation()=core::Vector3(-.4,-.55,.665);
  lower.collision=core::CollisionBox{pose,{.5,.4,.25}};
  require(!admits(),"exact retained solid overrides nominal face contact");
  // Nearly parallel edges have a short cross product. Its scale must
  // not turn a 1.5 mm penetration into numerical contact.
  lower.collision->pose.linear()=Eigen::AngleAxisd(.001,core::Vector3::UnitZ()).toRotationMatrix();
  lower.collision->pose.translation().z()=.6565;
  require(!admits(),"normalised edge axes reject excess penetration");
  lower.collision->pose.translation().z()=.6555;
  require(lower.overlaps(p.envelope),"projection still sees sub-millimetre overlap");
  require(admits(),"shallow physical contact uses shared tolerance");
  lower.collision->pose.translation().z()=.655;
  require(admits(),"exact retained face contact");
  scene.clearance_columns.push_back({{-.4,-.55,.79},{-.38,-.53,.79}});
  require(!admits(),"full contact cannot waive a high model column");
  scene.clearance_columns.clear();
  scene.blocked.push_back({{-.4,-.55,.78},{-.38,-.53,.80}});
  require(!admits(),"one unknown volume cell blocks even full contact");
  scene.blocked.clear();
  scene.placed.push_back({"side",{{-.16,-.75,.53},{-.05,-.35,.79}},std::nullopt});
  require(!admits(),"adjacent overlap without its own contact");
  scene.placed.back().bounds.upper.z()=1.;
  require(!admits(),"lateral collision");
}

int main() {
  try {
    check_unmeasured_raised_stacking_refused();
    check_anti_parallel_admits_and_flags();
    check_parallel_rejects();
    check_outside_uncertainty_rejects();
    check_missing_carried_direction_rejects();
    check_mixed_support_rejects();
    check_all_patches_alternating_admit();
    check_wrap_near_pi();
    check_cross_yaw_rejects();
    check_floor_unaffected_by_raised_evidence();
    check_forecast_stamps_carried_direction();
    check_continuous_forecast_and_layers();
    check_json_adapter();
    check_full_contact_still_checks_volume();
    std::cout<<"stack direction controls passed"<<std::endl;
    return 0;
  } catch (const std::exception& error) {
    std::cout<<"FAILED: "<<error.what()<<std::endl;
    return 1;
  }
}
