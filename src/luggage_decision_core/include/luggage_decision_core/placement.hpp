#pragma once
#include "luggage_decision_core/types.hpp"

namespace luggage_decision_core {
struct PlacementBatch {
  std::vector<Placement> placements;
  std::size_t considered = 0;
  std::size_t rejected = 0;
  bool truncated = false;
};
class PlacementRegions {
 public:
  PlacementBatch generate(const SceneGeometry&, const Box&, std::size_t limit,
                          const std::function<bool()>& may_continue) const;
  bool admit(const SceneGeometry&, Placement&) const;
};
std::vector<Binding> bind_grasps(const SceneGeometry&, const Box&, const Placement&,
                               std::size_t contact_limit);
Bounds complete_top_cells(const SceneGeometry& scene, const Bounds& nominal);
void forecast_placement(SceneGeometry& scene, const Binding& binding);
struct Selection {
  Binding first;
  double predicted_volume_m3 = 0.;
  std::size_t predicted_count = 0;
  std::size_t expanded = 0;
  double exposed_support_proxy_m2 = 0.;
  double peak_z_container = 0.;
  double entrance_volume_m3 = 0.;
  double first_motion_proxy_m = 0.;
};
std::vector<Selection> select_lookahead(const SceneGeometry&, const std::vector<Box>&,
                                      const SearchConfig&, const std::function<bool()>&);
}  // namespace luggage_decision_core
