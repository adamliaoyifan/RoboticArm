#pragma once

#include "uld_occ_observer/profiling.hpp"
#include "uld_occ_observer/elevation.hpp"
#include "uld_occ_observer/types.hpp"
#include "uld_occ_observer/ray_evidence.hpp"
#include <bitset>
#include <octomap/OcTree.h>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <vector>

namespace uld_occ_observer {
class UldDomain;

// Default false. When true, one representative endpoint per OcTreeKey casts the
// free ray. Occupied cells are still collected from every original endpoint.
struct OccupancyModelConfig {
  double prob_hit{0.7};
  double prob_miss{0.4};
  double occupancy_threshold{0.5};
  double clamping_min{0.1192};
  double clamping_max{0.971};
  // Absent/equal means the byte-compatible single-threshold model.
  std::optional<double> occupancy_free_threshold;
  double free_threshold() const { return occupancy_free_threshold.value_or(occupancy_threshold); }
  bool hysteresis_enabled() const { return free_threshold() < occupancy_threshold; }
  void validate() const;
  bool is_default() const;
};

struct OccupancyScanOptions {
  bool discretize_endpoints = false;
  const std::vector<std::uint8_t>* structure_terminal = nullptr;
  double free_ray_pullback_m = 0.0;
  bool local_surface = false;
  RayPolicy ray_policy = RayPolicy::Recorded;
  double lidar_floor_range_error_m = 0.;
};

struct OccupancyScan {
  // Unique first-visit order, with all occupied keys removed before completion.
  std::vector<octomap::OcTreeKey> free_cells;
  octomap::KeySet occupied_cells;
  std::size_t rays_attempted{};
  std::size_t endpoints_used{};
  std::size_t pullback_short_rays{};
 private:
  friend class OccupancyGrid;
  bool complete_{false};
  bool local_surface_ = false;
  RayPolicy policy_ = RayPolicy::Recorded;
  Vec3 origin_{};
  // Negative membership test only. A collision still requires the full key lookup.
  std::bitset<65536> surface_keys_;
  ray_evidence::Cells<double> hit_z_;
  ray_evidence::Cells<ray_evidence::Evidence> misses_;
};

struct OccupancyMutation {
  CellIndex index;
  bool hit{};
  bool existed{};
  bool old_occupied{};
  bool occupied{};
  float old_log_odds{};
  float new_log_odds{};
};

CellIndex cell_index_from_key(const octomap::OcTreeKey& key);
octomap::OcTreeKey key_from_cell_index(CellIndex index);

// Sole owner of the OcTree. Ray keys, KeySet dedup, and probability writes live here.
class OccupancyGrid {
 public:
  // Limit is for two-bit scratch only, not the output lists or probability tree.
  explicit OccupancyGrid(double resolution, std::size_t bitmap_limit_bytes = 64U * 1024U * 1024U,
                         OccupancyModelConfig model = {});
  // Overwrites out. On failure out may contain a partial result; do not apply it.
  // apply() rejects an incomplete scan. Scratch is reset even after a failed frame.
  void collect(OccupancyScan& out, const Vec3& origin_uld, const std::vector<Vec3>& endpoints_uld,
               const UldDomain& domain, OccupancyScanOptions options, OccupancyDiagnostic& diagnostic);
  // Complete scan required. Successful return includes parent maintenance.
  // Not transactional: after a write/allocation exception, discard/reset/restore
  // the owning store before reuse; tree, blocks and identity may disagree.
  std::vector<OccupancyMutation> apply(const OccupancyScan& scan, OccupancyDiagnostic& diagnostic);
  // Separate post-fusion pass under the writer lock. No evidence feeds back into OCC.
  void configure_elevation(const UldDomain& domain, ElevationConfig config);
  void update_elevation(const UldObservation& frame, const UldDomain& domain,
                        const std::vector<std::uint8_t>& terminals, double floor_error_m,
                        const OccupancyScan& scan, const std::vector<OccupancyMutation>& mutations);
  const std::vector<ElevationStats>& elevation() const { return elevation_; }
  std::size_t elevation_bytes() const;
  void reset();
  std::string serialize() const;
  static OccupancyGrid fromCheckpointBytes(const std::string& tree_bytes,
                                           double expected_resolution,
                                           OccupancyModelConfig model = {});
  const OccupancyModelConfig& model_config() const { return model_; }
  // Last measured endpoint height per voxel (container_link), read-only for
  // snapshot capture. Callers copy under the store's writer lock.
  const ray_evidence::Cells<double>& measured_z() const { return measured_z_; }
  float occupancy_threshold_log_odds() const;
  bool occupied(CellIndex index) const;
  void validateLeaves(const UldDomain& domain) const;
  void forEachLeaf(const std::function<void(CellIndex, float)>& visit) const;
  std::size_t nodeCount() const;
  std::size_t memoryUsage() const;
 private:
  // Octomap owns probabilities only. These finest keys retain OCCUPIED below
  // L_occ until <= L_free. Store blocks copy this classification from mutations;
  // never reconstruct it with OcTree::isNodeOccupied inside the hysteresis band.
  std::set<CellIndex> retained_occupied_;
  enum class Visit { Inactive, FirstActive, RepeatedActive };
  std::optional<RayPolicy> applied_policy_;
  ray_evidence::Cells<double> measured_z_;
  ray_evidence::Cells<ray_evidence::Signature> last_miss_;
  void recordRay(OccupancyScan& scan, const octomap::OcTreeKey& key, const UldDomain& domain,
                 Vec3 delta, Vec3 endpoint, bool cargo_return,
                 const ray_evidence::Signature& signature) const;
  void integrateMiss(octomap::OcTreeNode& node, const octomap::OcTreeKey& key,
                     const OccupancyScan& scan, bool old_occupied);
  void beginFrame(const UldDomain& domain);
  Visit visitCell(CellIndex index, const UldDomain& domain);
  void configure();
  // Copies the old state before any write: a search may return a coarse leaf.
  void applyKey(const octomap::OcTreeKey& key, bool hit, const OccupancyScan& scan,
                std::vector<OccupancyMutation>& mutations);
  void castFreeRay(OccupancyScan& scan, OccupancyDiagnostic& diagnostic, const UldDomain& domain,
                   const octomap::point3d& origin, octomap::KeyRay& ray, const Vec3& endpoint_uld,
                   const octomap::point3d& endpoint_om, const octomap::OcTreeKey& endpoint_key,
                   bool admit_occupied, double free_ray_pullback_m, bool floor_return = false);
  void collectDiscretized(OccupancyScan& out, const Vec3& origin_uld,
                          const std::vector<Vec3>& endpoints_uld, const UldDomain& domain,
                          double free_ray_pullback_m, OccupancyDiagnostic& diagnostic);
  struct Column {
    double best_cos{};
    double scan_best_cos{};
    double scan_sum_z_container{};
    std::uint32_t scan_hits{};
    int highest{-1};
  };
  ElevationConfig elevation_config_;
  double floor_z_container_{};
  std::vector<Column> columns_;
  std::vector<ElevationStats> elevation_;
  double resolution_;
  OccupancyModelConfig model_;
  std::unique_ptr<octomap::OcTree> tree_;
  // Owned by this grid, used only under the Store's existing writer lock.
  // 32 cells/word: 00 unseen, 01 inactive, 10 active. Never indexed outside shape.
  std::size_t bitmap_limit_bytes_;
  CellIndex frame_shape_{};
  std::vector<std::uint64_t> frame_visits_;
};
}  // namespace uld_occ_observer
