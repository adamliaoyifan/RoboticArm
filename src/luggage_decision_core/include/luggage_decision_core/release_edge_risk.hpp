#pragma once
#include "luggage_decision_core/types.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace luggage_decision_core {
namespace detail {
struct ReleaseOverlap {
  int64_t count = 0;
  double up[2] = {-INFINITY, -INFINITY};
  double down[2] = {INFINITY, INFINITY};
};

inline ReleaseOverlap release_overlap(const SceneGeometry& scene, const Binding& binding) {
  ReleaseOverlap result;
  const double pitch=scene.surface_pitch_m;
  if (!(pitch>0.) || !(binding.release_gap_m>=0.) || scene.placed.empty()) return result;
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
  const auto first_cell=[&](double v,int i) {
    return std::floor((v-scene.surface_origin_xy[i])/pitch+1e-10);
  };
  const auto last_cell=[&](double v,int i) {
    return std::ceil((v-scene.surface_origin_xy[i])/pitch-1e-10)-1.;
  };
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
    ++result.count;
    for (int i=0;i<2;++i) {
      result.up[i]=std::max(result.up[i],(last[i]+1.)*pitch+scene.surface_origin_xy[i]-release.lower[i]);
      result.down[i]=std::min(result.down[i],first[i]*pitch+scene.surface_origin_xy[i]-release.upper[i]);
    }
  }
  return result;
}
}  // namespace detail

// Retained cargo whose oriented collision box shares at least one surface-
// raster cell in X or Y with the frozen release collision envelope while their
// Z ranges overlap. Such a cell is model-projected free space at the cargo
// boundary that a small real-versus-model surface difference can turn into a
// sensor hit on the release path. Ranking proxy only: it never rejects, adds
// no padding and reads no cell outside the prepare-time scene.
inline int64_t release_boundary_cells(const SceneGeometry& scene, const Binding& binding) {
  return detail::release_overlap(scene,binding).count;
}

// Lateral container-X/Y shifts that move the frozen release collision envelope
// onto the next raster cell boundary away from every retained cargo box it
// currently shares a cell with. Empty per axis when the envelope is already
// clear. Candidates proposed from these shifts still pass the unchanged
// admission and binding checks; nothing here rejects or moves a settled pose.
inline std::array<std::vector<double>,2> release_clearing_shifts(const SceneGeometry& scene,
                                                                 const Binding& binding) {
  const auto overlap=detail::release_overlap(scene,binding);
  std::array<std::vector<double>,2> shifts;
  for (int i=0;i<2;++i) {
    if (overlap.up[i]>-INFINITY) shifts[i].push_back(overlap.up[i]);
    if (overlap.down[i]<INFINITY) shifts[i].push_back(overlap.down[i]);
  }
  return shifts;
}
}  // namespace luggage_decision_core
