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
int main() {
  try {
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
    core::Binding shifted{placement(.05284760404868515),contact,core::Pose::Identity(),core::Pose::Identity(),.05};
    require(core::release_boundary_cells(scene,fragile)==1,"fragile release shares the boundary cell");
    require(core::release_boundary_cells(scene,shifted)==0,"cell-boundary shift clears every cargo cell");
    const auto shifts=core::release_clearing_shifts(scene,fragile);
    require(shifts[0].size()==2 && std::abs(shifts[0].front()-.01)<1e-9,
            "first X shift reaches the next free raster cell");
    const auto clear=core::release_clearing_shifts(scene,shifted);
    require(clear[0].empty() && clear[1].empty(),"clear release proposes no shifts");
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
    // Pinned region: one support layer, quota one, and a patch that covers the
    // fragile footprint plus the +10 mm clearing shift and nothing else. The
    // shifted center may only appear in the adaptive batch that proposes it.
    auto pinned=volume3_scene();
    pinned.supports.clear();
    pinned.supports.push_back({{{-.205,-.05,.53},{.3011,.45,.53}},.53,true,"floor-evidence"});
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
    std::cout<<"{\"pass\":true,\"controls\":[\"release_boundary_cells\",\"selection_key_order\",\"observed_select_clear\",\"batch_keeps_fragile\",\"adaptive_shift_proposed\",\"legacy_no_shifts\"]}"<<std::endl;
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
