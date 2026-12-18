#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/json_adapter.hpp"
#include <json/json.h>
#include <algorithm>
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

// Open floor with one full-footprint support patch: every wall candidate binds,
// so generate() results isolate the inset effect on the horizontal wall gates.
core::SceneGeometry inset_scene(double inset) {
  core::SceneGeometry scene;
  scene.hull={core::Vector3(-.745,-.985,.53),core::Vector3(.745,.985,1.19)};
  scene.identity="synthetic-inset";
  scene.surface_pitch_m=.02;
  scene.surface_origin_xy={-.745,-.985};
  scene.min_support_ratio=.6;
  scene.hull_margin_m=.02;
  scene.supports.push_back({{{-.745,-.985,.53},{.745,.985,.53}},.53,true,"floor-evidence"});
  scene.eval_placement_inset_m=inset;
  return scene;
}

core::Box inset_box() {
  core::Box box;box.id="b5";box.dimensions_wdh={.4957,.3812,.2472};
  box.bearing_direction=core::DirectionEvidence{core::pi,"body_slope",.01,.9};
  core::Contact contact;contact.box_from_tool=core::Pose::Identity();
  contact.observation_id="synthetic-top";
  contact.collision_dimensions_wdh={.5156952080973696,.40115415015789174,.2471541780758122};
  contact.tool_from_collision_box=core::Pose::Identity();
  contact.offset_box_m={0.,0.,.1235770890379061};
  contact.contact_point_tool_m=contact.offset_box_m;
  box.contacts.push_back(contact);
  return box;
}

core::Placement placement_at(const core::Box& box,double lower_x,double lower_y,double lower_z) {
  core::Placement p;p.box_id=box.id;p.directed_yaw_deg=0;
  p.container_from_box.translation()=core::Vector3(lower_x+box.dimensions_wdh.x()/2.,
                                                   lower_y+box.dimensions_wdh.y()/2.,
                                                   lower_z+box.dimensions_wdh.z()/2.);
  p.envelope={core::Vector3(lower_x,lower_y,lower_z),
              core::Vector3(lower_x+box.dimensions_wdh.x(),lower_y+box.dimensions_wdh.y(),
                            lower_z+box.dimensions_wdh.z())};
  return p;
}

bool near(double a,double b,double epsilon=1e-9) { return std::abs(a-b)<=epsilon; }

int main() {
  try {
    constexpr double margin=.02,inset=.03,edge=margin+inset;
    core::Box box=inset_box();
    auto more=[](){return true;};
    auto baseline=core::PlacementRegions().generate(inset_scene(0.),box,32,more,{});
    auto inset_batch=core::PlacementRegions().generate(inset_scene(inset),box,32,more,{});
    require(!baseline.placements.empty() && !inset_batch.placements.empty(),"open floor must place");
    // Every admitted candidate sits at least margin+inset from the x,y walls.
    for (const auto& p : inset_batch.placements) {
      require(p.envelope.lower.x()>=-.745+edge-1e-9 && p.envelope.upper.x()<=.745-edge+1e-9,
              "x walls honor the evaluation inset");
      require(p.envelope.lower.y()>=-.985+edge-1e-9 && p.envelope.upper.y()<=.985-edge+1e-9,
              "y walls honor the evaluation inset");
    }
    // The baseline batch still contains the flush-at-margin wall candidate.
    auto flush=std::find_if(baseline.placements.begin(),baseline.placements.end(),
                            [&](const core::Placement& p) {
                              return near(p.envelope.lower.x(),-.745+margin) &&
                                     near(p.envelope.lower.y(),-.985+margin);
                            });
    require(flush!=baseline.placements.end(),"baseline keeps the margin wall candidate");
    // z behavior is identical: same envelope z spans survive at the same centers.
    const auto z_spans=[](const core::PlacementBatch& b) {
      std::vector<std::pair<double,double>> spans;
      for (const auto& p : b.placements) spans.emplace_back(p.envelope.lower.z(),p.envelope.upper.z());
      std::sort(spans.begin(),spans.end());
      return spans;
    };
    require(z_spans(baseline)==z_spans(inset_batch),"inset leaves the z layers unchanged");
    // Direct admission: the baseline-flush placement passes at inset zero and
    // fails at inset 0.03; the shifted placement passes; the z ceiling rule is
    // untouched (a box top at hull upper minus margin still admits).
    auto flush_placement=placement_at(box,-.745+margin,-.985+margin,.53);
    require(core::PlacementRegions().admit(inset_scene(0.),box,flush_placement),"margin placement admits without inset");
    require(!core::PlacementRegions().admit(inset_scene(inset),box,flush_placement),"inset rejects the margin placement");
    auto shifted=placement_at(box,-.745+edge,-.985+edge,.53);
    require(core::PlacementRegions().admit(inset_scene(inset),box,shifted),"inset placement admits");
    auto ceiling=placement_at(box,-.745+edge,-.985+edge,1.19-margin-box.dimensions_wdh.z());
    auto elevated=inset_scene(inset);
    auto& elevated_patch=elevated.supports.emplace_back(
        core::SupportPatch{{{-.695,-.935,ceiling.envelope.lower.z()},
                            {.695,.935,ceiling.envelope.lower.z()}},
                           ceiling.envelope.lower.z(),true,"elevated-evidence"});
    elevated_patch.measured_direction=core::DirectionEvidence{0.,"body_slope",.01,.9};
    require(core::PlacementRegions().admit(elevated,box,ceiling),"inset does not touch the z ceiling rule");
    auto above=placement_at(box,-.745+edge,-.985+edge,1.19-margin-box.dimensions_wdh.z()+1e-6);
    require(!core::PlacementRegions().admit(elevated,box,above),"z ceiling still rejects above margin");

    // JSON adapter: absent field is zero, explicit value parses, negative and
    // non-finite values refuse the whole geometry.
    const char* geometry_base=R"({
      "identity":"synthetic-inset","frame":"container_absolute",
      "world_from_container":{"translation":[0.0,0.0,0.0],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},
      "hull":{"lower":[-0.745,-0.985,0.53],"upper":[0.745,0.985,1.19]},
      "hull_planes":[],"supports":[],"placed":[],"blocked":[]})";
    auto read_inset=[&](const std::function<void(Json::Value&)>& change) {
      auto value=parse_json(geometry_base);
      change(value);
      return core::read_geometry(value);
    };
    require(read_inset([](Json::Value&){}).eval_placement_inset_m==0.,"absent inset defaults to zero");
    require(read_inset([](Json::Value& v){v["eval_placement_inset_m"]=.03;}).eval_placement_inset_m==.03,
            "explicit inset parses");
    require(throws_invalid([&]{read_inset([](Json::Value& v){v["eval_placement_inset_m"]=-.01;});}),
            "negative inset refuses the geometry");
    require(throws_invalid([&]{read_inset([](Json::Value& v){v["eval_placement_inset_m"]=INFINITY;});}),
            "non-finite inset refuses the geometry");
    std::cout<<"{\"pass\":true,\"controls\":[\"inset_batch_wall_gate\",\"baseline_keeps_margin_wall\","
             <<"\"z_layers_unchanged\",\"admit_inset_gate\",\"z_ceiling_untouched\","
             <<"\"json_inset_parse_and_reject\"]}"<<std::endl;
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
