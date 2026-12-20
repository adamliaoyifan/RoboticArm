#include "luggage_decision_core/joint_planner.hpp"
#include "luggage_decision_core/release_edge_risk.hpp"
#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/selection_key.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace core=luggage_decision_core;
void require(bool value, const char* reason) { if (!value) throw std::runtime_error(reason); }

// Reproduces the closed5 group 3 box 5 boundary: retained cargo face at
// x=-0.2196 inside raster cell 26, fragile release envelope edge at -0.215 in
// the same cell, +10 mm shift landing exactly on the cell boundary.
core::SceneGeometry volume3_scene() {
  core::SceneGeometry scene;
  scene.hull={core::Vector3(-.745,-.985,.53),core::Vector3(.745,.985,1.19)};
  scene.identity="synthetic-volume3";
  scene.surface_pitch_m=.02;
  scene.surface_origin_xy={-.745,-.985};
  scene.min_support_ratio=.6;
  scene.supports.push_back({{{-.205,-.05,.53},{.4,.45,.53}},.53,true,"floor-evidence"});
  core::CollisionBox neighbor;
  neighbor.pose=core::Pose::Identity();
  neighbor.pose.translation()=core::Vector3(-.4773,.1793,.6536);
  neighbor.dimensions={.5154,.3886,.2472};
  scene.placed.push_back({"neighbor-3",
                          core::Bounds{core::Vector3(-.735,-.015,.53),core::Vector3(-.2196,.3736,.7772)},neighbor});
  return scene;
}
void check_binding_schedule(core::SceneGeometry scene,core::Binding fragile) {
  auto eccentric=fragile;
  eccentric.contact.observation_id="offset";
  eccentric.contact.box_from_tool.translation().x()+=.01;
  eccentric.contact.offset_box_m.x()+=.01;
  require(core::release_boundary_cells(scene,eccentric)==0,"use the actual contact transform");
  auto fallback=fragile;
  fallback.placement.container_from_box.translation().y()+=.01;
  std::vector<core::BindingRound> jobs{{{0,1.,fragile,0},{0,1.,fallback,0}},
                                      {{0,1.,eccentric,0},{0,1.,eccentric,1}}};
  const auto order=core::schedule_bindings(scene,jobs,true);
  require(order.size()==4 && order.front().contact_rank==1 &&
          order.front().jobs.front().binding.contact.observation_id=="offset",
          "later clear contact must precede the first risky one");
  require(order[1].jobs.front().binding.placement.container_from_box.matrix()==
          fallback.placement.container_from_box.matrix(),"cover another lane before retries");
  require(order[2].jobs.front().gap_slot==1 && order[3].contact_rank==0,
          "defer shared jobs without losing gap or contact rank");

  auto& cargo=*scene.placed.front().collision;
  cargo.dimensions.z()=.03;
  cargo.pose.translation().z()=.545;
  auto low=fragile;
  low.release_gap_m=.01;
  require(core::release_boundary_cells(scene,low)==1 &&
          core::release_boundary_cells(scene,fragile)==0,"only the low gap intersects the neighbor");
  const auto rotated=core::schedule_bindings(scene,{{{0,1.,low,0},{0,1.,fragile,1}}},true);
  require(rotated.front().jobs.front().binding.release_gap_m==.05,
          "score the actual gap after rotation");
  const auto legacy=core::schedule_bindings(scene,{{{0,1.,low,0},{0,1.,fragile,1}}},false);
  require(legacy.front().jobs.front().binding.release_gap_m==.01,"legacy order is unchanged");
}

// Two perpendicular neighbors share different edge cells. Neither axis
// by itself clears both. A one-slot quota must keep the diagonal correction.
void check_corner() {
  core::SceneGeometry scene;
  scene.identity="corner";
  scene.hull={{0.,0.,0.},{1.,1.,1.}};
  scene.surface_pitch_m=.02;
  scene.supports.push_back({{{.15,.15,0.},{.55,.55,0.}},0.,true,"floor"});
  scene.placed.push_back({"east",{{.55,.18,0.},{.8,.53,.2}},std::nullopt});
  scene.placed.push_back({"south",{{.17,0.,0.},{.53,.15,.2}},std::nullopt});
  core::Box box;
  box.id="corner-box";box.dimensions_wdh={.3,.3,.2};
  core::Contact contact;
  contact.observation_id="top";
  contact.offset_box_m=contact.contact_point_tool_m={0.,0.,.1};
  contact.collision_dimensions_wdh=box.dimensions_wdh;
  box.contacts.push_back(contact);
  core::SearchConfig config;
  config.vertical.adaptive=true;
  config.vertical.release_gap_candidates_m={.05,.01};
  config.beam_width=config.placements_per_box=1;
  const auto choose=[&](){
    const auto picks=core::select_lookahead(scene,{box},config,[]{return true;});
    require(picks.size()==1,"single-slot beam");
    return picks.front().first;
  };
  const auto shifted=choose();
  require(shifted.placement.container_from_box.translation().isApprox(core::Vector3(.39,.31,.1),1e-10)
          && !core::release_boundary_cells(scene,shifted),"reserve the clear corner in the original slot");
  // A later bindable contact, or a higher gap, can clear the original
  // pose without spending the slot on a shifted center.
  auto offset=contact;
  offset.observation_id="inset";
  offset.box_from_tool.translation()=core::Vector3(-.01,.01,0.);
  offset.offset_box_m+=offset.box_from_tool.translation();
  box.contacts.push_back(offset);
  const auto alternate=choose();
  require(alternate.contact.observation_id=="inset" &&
          alternate.placement.container_from_box.translation().isApprox(core::Vector3(.4,.3,.1),1e-10),
          "beam uses a clear eccentric contact at the same pose");
  box.contacts.pop_back();
  for (auto& neighbor : scene.placed) neighbor.bounds.upper.z()=.03;
  config.vertical.release_gap_candidates_m={.01,.05};
  const auto high=choose();
  require(high.release_gap_m==.05 &&
          high.placement.container_from_box.translation().isApprox(core::Vector3(.4,.3,.1),1e-10),
          "beam uses a later clear gap at the same pose");
  for (auto& neighbor : scene.placed) neighbor.bounds.upper.z()=.2;
  scene.blocked.push_back({{.24,.2,0.},{.245,.4,.3}});
  require(core::release_boundary_cells(scene,choose())>0,"blocked shift cannot replace a legal pose");
  scene.blocked.clear();
  scene.release_reach=core::WristReach{{.4,.3,.15},{0.,0.,0.},.005};
  require(core::release_boundary_cells(scene,choose())>0,"unreachable shift cannot replace a legal pose");
}

int main() {
  try {
    check_corner();
    auto scene=volume3_scene();
    core::Box box;box.id="b5";box.dimensions_wdh={.4957,.3812,.2472};
    core::Contact contact;contact.box_from_tool=core::Pose::Identity();
    contact.observation_id="synthetic-top";
    contact.collision_dimensions_wdh={.5156952080973696,.40115415015789174,.2471541780758122};
    contact.tool_from_collision_box=core::Pose::Identity();
    contact.offset_box_m={0.,0.,.1235770890379061};
    contact.contact_point_tool_m=contact.offset_box_m;
    box.contacts.push_back(contact);
    auto placement=[&](double center_x) {
      core::Placement p;p.box_id="b5";p.directed_yaw_deg=0;
      p.container_from_box.translation()=core::Vector3(center_x,.1844,.6536);
      p.envelope={core::Vector3(center_x-.24785,.1844-.1906,.53),core::Vector3(center_x+.24785,.1844+.1906,.7772)};
      p.admissible_gaps_m={.05,.015,.01};
      return p;
    };
    core::Binding fragile{placement(.04284760404868515),contact,core::Pose::Identity(),core::Pose::Identity(),.05};
    check_binding_schedule(scene,fragile);
    core::Binding shifted{placement(.05284760404868515),contact,core::Pose::Identity(),core::Pose::Identity(),.05};
    require(core::release_boundary_cells(scene,fragile)==1,"fragile release shares the boundary cell");
    require(core::release_boundary_cells(scene,shifted)==0,"cell-boundary shift clears every cargo cell");
    core::Binding raised{fragile.placement,contact,core::Pose::Identity(),core::Pose::Identity(),.3};
    require(core::release_boundary_cells(scene,raised)==0,"z-disjoint release shares no cell");
    auto no_pitch=scene;no_pitch.surface_pitch_m=0.;
    require(core::release_boundary_cells(no_pitch,fragile)==0,"no raster pitch leaves the count at zero");
    auto no_cargo=scene;no_cargo.placed.clear();
    require(core::release_boundary_cells(no_cargo,fragile)==0,"no retained cargo leaves the count at zero");
    auto blocked_only=no_cargo;
    blocked_only.blocked.push_back({core::Vector3(-.215,-.0062,.58),core::Vector3(-.205,.375,.7772)});
    require(core::release_boundary_cells(blocked_only,fragile)==0,"sensor-occupied blocks are not model projections");

    core::Selection robust_sel,fragile_sel;
    robust_sel.first=shifted;fragile_sel.first=fragile;
    const auto legacy_fragile=core::selection_key(fragile_sel,1.19,false,false,true,0.);
    require(core::selection_key(robust_sel,1.19,false,false,true,0.,
                               core::release_boundary_cells(scene,shifted))<
            core::selection_key(fragile_sel,1.19,false,false,true,0.,
                                core::release_boundary_cells(scene,fragile)),
            "robust release ranks before fragile at equal support");
    require(core::selection_key(fragile_sel,1.19,false,false,true,0.,0)==legacy_fragile,
            "zero count reproduces the legacy key exactly");

    core::SearchConfig config;
    config.vertical.adaptive=true;
    config.vertical.release_gap_candidates_m={.05,.015,.01};
    config.lookahead_depth=1;config.placements_per_box=32;config.contacts_per_box=1;
    auto more=[]{return true;};
    auto picks=core::select_lookahead(scene,{box},config,more);
    require(!picks.empty(),"open floor must place");
    require(core::release_boundary_cells(scene,picks.front().first)==0,
            "observed adaptive search selects a release-clear placement");
    auto both=core::PlacementRegions().generate(scene,box,config.placements_per_box,more,
                                                config.vertical.release_gap_candidates_m);
    int64_t risky=0;
    for (const auto& p : both.placements)
      risky+=core::release_boundary_cells(scene,core::Binding{p,contact,core::Pose::Identity(),
                                                              core::Pose::Identity(),
                                                              p.admissible_gaps_m.empty()?.05:p.admissible_gaps_m.front()});
    require(risky>0,"generated batches must still contain fragile-type candidates");
    require(!both.placements.empty(),"nothing in the batch is rejected by the risk count");
    // Deep-first would otherwise pick the far patch edge directly. Block
    // that edge while leaving the fragile pose and its clearing shift free. The
    // shifted center may only appear in the adaptive batch that proposes it.
    auto pinned=volume3_scene();
    pinned.supports.clear();
    pinned.supports.push_back({{{-.205,-.05,.53},{.33,.45,.53}},.53,true,"floor-evidence"});
    pinned.blocked.push_back({{.315,-.05,.53},{.35,.45,1.}});
    core::SearchConfig adaptive=config;
    adaptive.placements_per_box=4;
    auto shift_batch=core::PlacementRegions().generate(pinned,box,adaptive.placements_per_box,more,
                                                       adaptive.vertical.release_gap_candidates_m);
    const auto has_center=[](const core::PlacementBatch& b,double x) {
      return std::any_of(b.placements.begin(),b.placements.end(),[&](const core::Placement& p) {
        return p.directed_yaw_deg==0 && std::abs(p.container_from_box.translation().x()-x)<1e-9;
      });
    };
    require(has_center(shift_batch,.05284760404868515),
            "adaptive region proposes the grid-boundary clearing shift");
    auto legacy_batch=core::PlacementRegions().generate(pinned,box,adaptive.placements_per_box,more,{});
    require(!has_center(legacy_batch,.05284760404868515),
            "legacy mode without a release gap policy adds no shift candidates");
    std::cout<<"{\"pass\":true,\"controls\":[\"release_boundary_cells\",\"selection_key_order\",\"observed_select_clear\",\"batch_keeps_fragile\",\"adaptive_shift_proposed\",\"legacy_no_shifts\",\"corner_reservation\",\"actual_binding_schedule\"]}"<<std::endl;
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
