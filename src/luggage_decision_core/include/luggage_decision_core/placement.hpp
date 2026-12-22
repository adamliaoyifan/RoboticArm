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
  explicit PlacementRegions(std::optional<double> max_combined_release_drop_m = std::nullopt)
      : max_combined_release_drop_m_(max_combined_release_drop_m) {}
  // Empty release_gap_candidates_m means the legacy single 50 mm release offset.
  PlacementBatch generate(const SceneGeometry&, const Box&, std::size_t limit,
                          const std::function<bool()>& may_continue,
                          const std::vector<double>& release_gap_candidates_m = {},
                          bool deep_first=true) const;
  bool admit(const SceneGeometry&, const Box&, Placement&) const;
 private:
  std::optional<double> max_combined_release_drop_m_;
};
std::vector<Binding> bind_grasps(const SceneGeometry&, const Box&, const Placement&,
                               std::size_t contact_limit, double release_gap_m=.05);
// Union of non-overlapping alternative locations for the current footprint,
// in units of one box area. A ranking proxy, never a reservation.
double remaining_footprints(const SceneGeometry&, const Placement&, const PlacementBatch&);
Bounds complete_top_cells(const SceneGeometry& scene, const Bounds& nominal);
// The carried direction stamps the hypothetical bearing surface this
// forecast creates, so deeper lookahead layers keep enforcing measured
// alternation. Absent evidence leaves the hypothetical surface unmeasured.
void forecast_placement(SceneGeometry& scene, const Binding& binding,
                        const std::optional<DirectionEvidence>& carried_direction
                            = std::nullopt);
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
struct PackingOrder {
  bool deep_first=true;
  std::optional<Eigen::Vector2d> opening_y;
};
std::vector<Selection> select_lookahead(const SceneGeometry&, const std::vector<Box>&,
                                      const SearchConfig&, const std::function<bool()>&,
                                      PackingOrder order={});
}  // namespace luggage_decision_core
