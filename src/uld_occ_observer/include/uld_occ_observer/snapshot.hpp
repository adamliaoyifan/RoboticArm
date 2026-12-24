#pragma once
#include "uld_occ_observer/resource_usage.hpp"
#include "uld_occ_observer/elevation.hpp"
#include "uld_occ_observer/geometry.hpp"
#include "uld_occ_observer/profiling.hpp"
#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <vector>

namespace uld_occ_observer {
struct SnapshotIdentity {
  std::uint64_t epoch{}, map_revision{}, observed_revision{};
  std::int64_t last_integrated_stamp_ns{};
  std::string geometry_hash, config_digest, clock_domain;
  std::string initialization_id, declared_by;
  std::int64_t initialization_stamp_ns{};
  std::string verified_empty_sha256;
};
struct CellValue {
  float log_odds;
  // Sensor classification is copied from OccupancyGrid's stateful transition,
  // including hysteresis. It is not recomputed from this probability by readers.
  // Pack provenance flags so the fifth source bit does not grow every native
  // voxel from 8 to 12 bytes. Wire formats serialize fields, never this layout.
  bool occupied : 1;
  bool declared_free : 1;
  bool structural : 1;
  bool verified_empty : 1;
  bool cargo_model : 1;
  constexpr CellValue(float odds = 0, bool occupied_value = false,
      bool declared_value = false, bool structural_value = false,
      bool verified_value = false, bool cargo_value = false)
      : log_odds(odds), occupied(occupied_value), declared_free(declared_value),
        structural(structural_value), verified_empty(verified_value), cargo_model(cargo_value) {}
};
static_assert(sizeof(CellValue) <= 8, "Native cargo provenance must not enlarge each voxel");
// One edge length for block coordinates, the directory, and this storage.
inline constexpr int kBlockEdge = 8;
inline constexpr int kBlockCells = kBlockEdge * kBlockEdge * kBlockEdge;

// Fixed slots. Unknown is only the clear bit in known_; a zero log-odds value
// can still be a known free cell. Writes go through write(); callers do not
// touch the arrays or the count.
class CellBlock {
 public:
  // Occupancy accounting: each object (with its shared control block) is
  // released exactly once, wherever its last owner drops it.
  ~CellBlock() {
    AllocationTotals::instance().subtract(
        "block_allocations", sizeof(CellBlock) + kControlBlockBytes);
  }
  bool read(std::uint16_t offset, CellValue& value) const;
  // True only when this offset was unknown. A later probability change returns false.
  bool write(std::uint16_t offset, CellValue value);
  std::size_t known_count() const { return known_count_; }
  template <class Visitor>
  void for_each_known(Visitor&& visitor) const {
    for (std::size_t word = 0; word < known_.size(); ++word) {
      auto bits = known_[word];
      while (bits != 0) {
        const int bit = __builtin_ctzll(bits);
        const auto offset = static_cast<std::uint16_t>(word * 64u + static_cast<unsigned>(bit));
        visitor(offset, values_[offset]);
        bits &= bits - 1;
      }
    }
  }

 private:
  std::array<CellValue, kBlockCells> values_{};
  std::array<std::uint64_t, kBlockCells / 64> known_{};
  std::size_t known_count_{};
};
using BlockRegistry = std::map<CellIndex, std::shared_ptr<const CellBlock>>;
struct CellSample { CellIndex index; bool active{}, known{}; CellValue value; };
struct CellPage { std::vector<CellSample> cells; std::size_t next_cursor{}; bool done{}; };
struct SurfaceColumn {
  int x{}, y{};
  std::size_t active_count{}, known_count{}, sensor_known_count{};
  bool has_occupied{};
  double top_z{};
  // Comparison-only measured endpoint height (cargo_grid.md). NaN top means
  // absent; consumers fall back to top_z and never grant contact from this.
  bool has_measured{};
  double measured_top_z{};
};

struct SurfaceCache {
  ~SurfaceCache();
  std::vector<double> measured_top_z;
  std::vector<ElevationStats> elevation;
  std::string elevation_evidence_digest;
  std::uint64_t evidence_bytes() const {
    return measured_top_z.capacity() * sizeof(double)
        + elevation.capacity() * sizeof(ElevationStats)
        + heap_string_bytes(elevation_evidence_digest);
  }
  std::mutex mutex;
  std::shared_ptr<const std::vector<SurfaceColumn>> value;
};

class Snapshot {
 public:
  Snapshot(SnapshotIdentity identity, std::shared_ptr<const UldDomain> domain,
           BlockRegistry blocks, std::shared_ptr<SurfaceCache> surface_cache = nullptr,
           std::vector<std::string> cargo_geometry_records = {},
           std::vector<std::uint32_t> cargo_sensor_free_indices = {},
           std::vector<double> measured_top_z = {},
           std::vector<ElevationStats> elevation = {});
  const std::vector<ElevationStats>& elevation() const { return surface_cache_->elevation; }
  const std::string& elevation_evidence_digest() const {
    return surface_cache_->elevation_evidence_digest;
  }
  const std::vector<std::uint32_t>& cargo_sensor_free_indices() const { return cargo_sensor_free_indices_; }
  const std::vector<std::string>& cargo_geometry_records() const { return cargo_geometry_records_; }
  const SnapshotIdentity& identity() const { return identity_; }
  CellSample cell(CellIndex index) const;
  std::size_t validate_cell_page(CellIndex begin, CellIndex end, std::size_t cursor,
                                 std::size_t limit) const;
  void validate_column_page(std::size_t cursor, std::size_t limit, bool elevation = false) const;
  CellPage read_cells(CellIndex begin, CellIndex end, std::size_t cursor,
                      std::size_t limit) const;
  std::shared_ptr<const std::vector<SurfaceColumn>> surface(SurfaceProfile* profile = nullptr) const;
  std::shared_ptr<const Snapshot> with_identity(SnapshotIdentity identity) const;
  const std::shared_ptr<const UldDomain>& domain() const { return domain_; }
  // Walks every known cell with its grid index (the surface() walk, exposed
  // for the free-space query's prefix sums). Defined in snapshot.cpp where
  // block_storage.hpp's layout helpers are visible.
  void for_each_known_cell(
      const std::function<void(const CellIndex&, const CellValue&)>& visitor) const;
  std::size_t block_count() const { return blocks_.size(); }
  std::uint64_t directory_entries() const { return blocks_.size(); }
  void collect_blocks(std::vector<std::shared_ptr<const CellBlock>>& out) const;
  std::uint64_t surface_cache_allocated_bytes() const;
  const SurfaceCache* surface_cache() const;
  std::uint64_t known_entry_count() const;
  static CellIndex block_index(CellIndex index);
  ~Snapshot();
 private:
  const SnapshotIdentity identity_;
  const std::shared_ptr<const UldDomain> domain_;
  const BlockRegistry blocks_;
  // Declared before surface_cache_ so the init list can use it: true when
  // this snapshot CREATED the cache (counted once here), false when it
  // shares an existing one (never re-counted).
  const std::vector<std::string> cargo_geometry_records_;
  const std::vector<std::uint32_t> cargo_sensor_free_indices_;
  std::size_t cargo_record_bytes_{};
  const bool fresh_surface_cache_;
  const std::shared_ptr<SurfaceCache> surface_cache_;
  // Ownership-ledger id (0 when tracing is disabled): identity for the
  // reset-contract judge to pair view byte classes with object lifecycles.
  std::uint64_t ownership_trace_id_{};
 public:
  std::uint64_t ownership_trace_id() const { return ownership_trace_id_; }
};
}  // namespace uld_occ_observer
