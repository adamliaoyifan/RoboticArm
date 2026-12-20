#pragma once
#include "luggage_decision_core/types.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace luggage_decision_core {
using ReleaseShifts = std::array<std::vector<double>,2>;

// Retained cargo whose oriented collision box shares at least one surface-
// raster cell in both X and Y with the frozen release collision envelope while their
// Z ranges overlap. Such a cell is model-projected free space at the cargo
// boundary that a small real-versus-model surface difference can turn into a
// sensor hit on the release path. Ranking proxy only: it never rejects, adds
// no padding and reads no cell outside the prepare-time scene.
inline int64_t release_boundary_cells(const SceneGeometry& scene, const Binding& binding,
                                      ReleaseShifts* shifts=nullptr) {
  const double pitch=scene.surface_pitch_m;
  if (!(pitch>0.) || !(binding.release_gap_m>=0.) || scene.placed.empty()) return 0;
  const auto& p=binding.placement;
  Bounds release;
  if ((binding.contact.collision_dimensions_wdh.array()>0.).all()) {
    Pose pose=p.container_from_box;
    pose.translation().z()+=binding.release_gap_m;
    release=oriented_bounds(pose*binding.contact.box_from_tool*binding.contact.tool_from_collision_box,
                            binding.contact.collision_dimensions_wdh);
  } else {
    release=p.envelope;
    release.lower.z()+=binding.release_gap_m;
    release.upper.z()+=binding.release_gap_m;
  }
  int64_t shared=0;
  const auto first_cell=[&](double v,int i) {
    return std::floor((v-scene.surface_origin_xy[i])/pitch+1e-10);
  };
  const auto last_cell=[&](double v,int i) {
    return std::ceil((v-scene.surface_origin_xy[i])/pitch-1e-10)-1.;
  };
  bool up[2]={},down[2]={};
  for (const auto& cargo : scene.placed) {
    const Bounds box=cargo.collision ? oriented_bounds(cargo.collision->pose,cargo.collision->dimensions)
                                     : cargo.bounds;
    if (box.upper.z()<=release.lower.z()+1e-10 || box.lower.z()>=release.upper.z()-1e-10) continue;
    double first[2],last[2],rel_first[2],rel_last[2];
    bool shares=true;
    for (int i=0;i<2;++i) {
      first[i]=first_cell(box.lower[i],i);last[i]=last_cell(box.upper[i],i);
      rel_first[i]=first_cell(release.lower[i],i);rel_last[i]=last_cell(release.upper[i],i);
      shares=shares && std::max(first[i],rel_first[i])<=std::min(last[i],rel_last[i]);
    }
    if (!shares) continue;
    ++shared;
    if (!shifts) continue;
    // Only move an edge across its own cell. A second neighbor touching
    // the other axis must not turn a one-cell correction into a box-width jump.
    for (int i=0;i<2;++i) {
      up[i]|=rel_first[i]==last[i];
      down[i]|=rel_last[i]==first[i];
    }
  }
  if (shifts) for (int i=0;i<2;++i) {
    const double origin=scene.surface_origin_xy[i];
    if (up[i]) (*shifts)[i].push_back((first_cell(release.lower[i],i)+1.)*pitch+origin-release.lower[i]);
    if (down[i]) (*shifts)[i].push_back(last_cell(release.upper[i],i)*pitch+origin-release.upper[i]);
  }
  return shared;
}

inline ReleaseShifts release_clearing_shifts(const SceneGeometry& scene,const Binding& binding) {
  ReleaseShifts shifts;
  release_boundary_cells(scene,binding,&shifts);
  return shifts;
}
}  // namespace luggage_decision_core
