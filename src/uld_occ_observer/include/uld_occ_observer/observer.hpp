#pragma once
#include "uld_occ_observer/occupancy_grid.hpp"
#include "uld_occ_observer/preprocessing.hpp"
#include "uld_occ_observer/snapshot.hpp"
#include "uld_occ_observer/profiling.hpp"
#include "uld_occ_observer/structural_occupancy.hpp"
#include "uld_occ_observer/verified_empty.hpp"
#include "uld_occ_observer/cargo_geometry.hpp"
#include <atomic>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <vector>

namespace uld_occ_observer {
void validate_lidar_ray_policy(RayPolicy policy, bool discretize_endpoints, bool local_surface);

struct UpdateReceipt {
  std::string status;
  std::string sensor_id, observation_id;
  std::int64_t input_stamp_ns{};
  // Subscription callback entry in CLOCK_MONOTONIC ns; 0 = not recorded.
  std::int64_t callback_enter_ns{};
  SnapshotIdentity identity;
  std::size_t raw_points{}, accepted_points{}, free_keys{}, hit_keys{};
  std::size_t changed_keys{}, occupancy_changed_keys{}, rebuilt_blocks{};
  UpdateProfile profile;
  double preprocessing_ms{}, preparation_ms{}, fusion_ms{}, total_ms{};
  // Diagnostic subset only; never consumed by fusion, validity or planning.
  std::vector<OccupancyMutation> evidence_mutations;
  bool evidence_incomplete{};
};
struct Checkpoint {
  SnapshotIdentity identity;
  std::string tree_bytes;
  std::map<std::string, std::int64_t> sensor_stamps;
  std::map<std::pair<std::string, std::string>, std::string> fingerprints;
  std::deque<std::pair<std::string, std::string>> fingerprint_order;
  // Authority is not restored automatically; retained records prevent renewal
  // by replay and preserve provenance for independent requalification.
  std::vector<VerifiedEmptyRegion> verification_history;
};
struct Diagnostics {
  SnapshotIdentity identity;
  std::size_t tree_nodes{}, known_cells{}, blocks{}, estimated_tree_bytes{};
  std::uint64_t received{}, integrated{}, rejected{}, duplicates{}, full_serializations{};
};

struct SnapshotRead {
  std::shared_ptr<const Snapshot> snapshot;
  std::int64_t query_time_ns{};
};

// Single mutation authority. Every update is fully prepared before touching the tree.
// ROS scheduling/queues, file IO, handles and clock conversion live outside this core.
class ObservationStore {
 public:
  ObservationStore(GeometryDescriptor descriptor, double resolution, DepthZConfig depth,
                   std::string clock_domain, std::string config_digest,
                   bool discretize_endpoints = false,
                   StructuralOccupancy structure = {},
                   double free_ray_pullback_m = 0.0,
                   double lidar_free_ray_pullback_m = 0.0,
                   OccupancyModelConfig model = {},
                   std::optional<double> cargo_support_z_max_m = std::nullopt,
                   bool lidar_local_surface = false,
                   RayPolicy lidar_ray_policy = RayPolicy::Recorded,
                   double lidar_floor_range_error_m = 0.0,
                   ElevationConfig elevation_stats = {});
  UpdateReceipt integrate(const OpticalObservation& observation,
                          ProfileMode profile_mode = ProfileMode::Off);
  // Configure once before the first observation; no dynamic observer policy.
  void set_evidence_cells(const std::vector<CellIndex>& cells);
  std::shared_ptr<const Snapshot> snapshot(std::int64_t now_ns = 0);
  // Sample a nonblocking, non-reentrant local clock after the writer lock.
  SnapshotRead snapshot_at(const std::function<std::int64_t()>& read_clock);
  std::optional<SnapshotRead> try_snapshot_at(const std::function<std::int64_t()>& read_clock);
  // Null when integrate holds the store mutex. Does not wait.
  std::shared_ptr<const Snapshot> try_snapshot(std::int64_t now_ns = 0);
  // The snapshot the store itself still owns. Does not build one and does not
  // require the caller to keep a handle. Empty before the first publish.
  std::shared_ptr<const Snapshot> retained_snapshot() const;
  Diagnostics diagnostics() const;
  std::uint64_t published_epoch() const;
  void collect_blocks(std::vector<std::shared_ptr<const CellBlock>>& out) const;
  std::uint64_t directory_entries() const;
  // Test probe. Invoked while integrate holds the store mutex. Production leaves it empty.
  void set_lock_probe_for_test(std::function<void()> probe);
  std::uint64_t reset(std::uint64_t expected_epoch);
  // Explicit initial condition, once per owner lifetime; never a sensor frame.
  SnapshotIdentity initialize_empty(std::uint64_t expected_epoch,
      const std::string& declaration_id, const std::string& declared_by,
      std::int64_t declaration_stamp_ns);
  using VerificationHistorySink = std::function<void(const std::vector<VerifiedEmptyRegion>&)>;
  void bind_verification_history(const std::vector<VerifiedEmptyRegion>& history,
                                 VerificationHistorySink sink);
  SnapshotIdentity apply_verified_empty(std::uint64_t expected_epoch,
      const VerifiedEmptyRegion& record, std::int64_t now_ns);
  SnapshotIdentity invalidate_verified_empty(std::uint64_t expected_epoch,
      const std::string& reason, const Vec3* begin_container = nullptr,
      const Vec3* end_container = nullptr);
  SnapshotIdentity apply_cargo_geometry(std::uint64_t expected_epoch,
      const CargoGeometry& geometry, const std::string& expected_previous_digest,
      const std::string& event_id, std::uint64_t expected_map_revision = 0,
      const CargoShrinkProof* proof = nullptr);
  void expire_verified_empty(std::int64_t now_ns);
  std::vector<VerifiedEmptyRegion> verification_history() const;
  std::shared_ptr<const UldDomain> domain() const { return domain_; }
  Checkpoint checkpoint() const;
  std::uint64_t restore(const Checkpoint& checkpoint, std::uint64_t expected_epoch);
 private:
  std::shared_ptr<const Snapshot> snapshot_unlocked(std::int64_t now_ns);
  SnapshotIdentity identity_unlocked() const;
  BlockRegistry composed_blocks_unlocked() const;
  void expire_verified_unlocked(std::int64_t now_ns);
  const std::shared_ptr<const UldDomain> domain_;
  const OpticalDepthPreprocessor preprocessor_;
  const std::string clock_domain_, config_digest_;
  const bool discretize_endpoints_;
  const StructuralOccupancy structure_;
  const double free_ray_pullback_m_;
  const double lidar_free_ray_pullback_m_;
  const std::optional<double> cargo_support_z_max_m_;
  // Opt-in lidar-only local anti-clearing; the depth path never retains.
  const bool lidar_local_surface_;
  const RayPolicy lidar_ray_policy_;
  const double lidar_floor_range_error_m_;
  const ElevationConfig elevation_stats_;
  mutable std::mutex mutex_;
  OccupancyGrid grid_;
  std::set<CellIndex> evidence_cells_;
  BlockRegistry blocks_;
  std::map<std::string, VerifiedEmptyRegion> verification_history_, active_verifications_;
  std::map<std::string, std::vector<CellIndex>> verified_cells_;
  std::set<CellIndex> invalidated_verification_cells_;
  std::string verified_empty_sha256_;
  std::map<std::string, CargoGeometry> cargo_geometry_;
  std::map<std::string, std::string> cargo_events_;
  // Receiver-owned transitions; old unchanged free never acquires a fresh stamp.
  std::map<CellIndex, std::int64_t> cargo_free_since_;
  VerificationHistorySink verification_history_sink_;
  mutable std::shared_ptr<const Snapshot> cached_snapshot_;
  std::uint64_t epoch_{1}, map_revision_{}, observed_revision_{};
  std::atomic<std::uint64_t> published_epoch_{1};
  std::function<void()> lock_probe_;
  std::int64_t last_integrated_stamp_ns_{};
  std::map<std::string, std::int64_t> sensor_stamps_;
  std::map<std::pair<std::string, std::string>, std::string> fingerprints_;
  std::deque<std::pair<std::string, std::string>> fingerprint_order_;
  std::size_t known_cells_{};
  std::string initialization_id_, declared_by_;
  std::int64_t initialization_stamp_ns_{};
  bool initialization_used_{false};
  std::uint64_t received_{}, integrated_{}, rejected_{}, duplicates_{};
  mutable std::uint64_t full_serializations_{};
};
std::string sha256(const std::string& bytes);
}  // namespace uld_occ_observer
