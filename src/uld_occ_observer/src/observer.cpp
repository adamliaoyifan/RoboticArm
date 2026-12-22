#include "uld_occ_observer/observer.hpp"
#include "uld_occ_observer/observation_fingerprint.hpp"
#include "uld_occ_observer/initial_empty.hpp"
#include "uld_occ_observer/resource_usage.hpp"
#include "uld_occ_observer/interface_trace.hpp"
#include "uld_occ_observer/block_storage.hpp"
#include <openssl/evp.h>
#include <optional>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <set>
#include <locale>
#include <algorithm>
#include <cmath>
#include <limits>

namespace uld_occ_observer {
namespace {
using Clock = std::chrono::steady_clock;
double milliseconds(Clock::time_point start, Clock::time_point end) {
  return std::chrono::duration<double, std::milli>(end-start).count();
}
}
static std::string hash_bytes(const void* data, std::size_t bytes) {
  unsigned char digest[EVP_MAX_MD_SIZE]; unsigned int size{};
  if (EVP_Digest(data, bytes, digest, &size, EVP_sha256(), nullptr) != 1)
    throw Error("HASH_FAILURE");
  std::ostringstream stream;
  for (unsigned int i = 0; i < size; ++i)
    stream << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(digest[i]);
  return stream.str();
}
std::string sha256(const std::string& bytes) {
  return hash_bytes(bytes.data(), bytes.size());
}

std::string elevation_digest(const std::vector<ElevationStats>& columns) {
  // Canonical little-endian <dqfI, no padding or redundant validity bit.
  static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ &&
                sizeof(ElevationStats) == 24 && sizeof(double) == 8 && sizeof(float) == 4);
  return hash_bytes(columns.data(), columns.size() * sizeof(ElevationStats));
}

void validate_lidar_ray_policy(RayPolicy policy, bool discretize_endpoints, bool local_surface) {
  if (policy == RayPolicy::Recorded) return;
  if (policy != RayPolicy::BoundedSurface) throw Error("INVALID_LIDAR_RAY_POLICY");
  if (discretize_endpoints) throw Error("RAY_POLICY_REQUIRES_MEASURED_ENDPOINTS");
  if (local_surface) throw Error("CONFLICTING_LIDAR_SURFACE_POLICIES");
}

ObservationStore::ObservationStore(GeometryDescriptor descriptor, double resolution,
    DepthZConfig depth, std::string clock_domain, std::string config_digest,
    bool discretize_endpoints, StructuralOccupancy structure,
    double free_ray_pullback_m, double lidar_free_ray_pullback_m,
    OccupancyModelConfig model, std::optional<double> cargo_support_z_max_m,
    bool lidar_local_surface, RayPolicy lidar_ray_policy, double lidar_floor_range_error_m,
    ElevationConfig elevation_stats)
    : domain_(std::make_shared<const UldDomain>(std::move(descriptor), resolution)),
      preprocessor_(depth), clock_domain_(std::move(clock_domain)),
      config_digest_(std::move(config_digest)), discretize_endpoints_(discretize_endpoints),
      structure_(std::move(structure)),
      free_ray_pullback_m_(free_ray_pullback_m),
      lidar_free_ray_pullback_m_(lidar_free_ray_pullback_m),
      cargo_support_z_max_m_(cargo_support_z_max_m),
      lidar_local_surface_(lidar_local_surface), lidar_ray_policy_(lidar_ray_policy),
      lidar_floor_range_error_m_(lidar_floor_range_error_m),
      elevation_stats_(elevation_stats),
      grid_(resolution, 64U * 1024U * 1024U, model) {
  grid_.configure_elevation(*domain_, elevation_stats_);
  validate_lidar_ray_policy(lidar_ray_policy_, discretize_endpoints_, lidar_local_surface_);
  if (!std::isfinite(lidar_floor_range_error_m_) || lidar_floor_range_error_m_ < 0. ||
      lidar_floor_range_error_m_ >= resolution ||
      (lidar_floor_range_error_m_ > 0. && lidar_ray_policy_ != RayPolicy::BoundedSurface))
    throw Error("INVALID_LIDAR_FLOOR_RANGE_ERROR");
  if (!std::isfinite(free_ray_pullback_m_) || free_ray_pullback_m_ < 0.0 ||
      !std::isfinite(lidar_free_ray_pullback_m_) || lidar_free_ray_pullback_m_ < 0.0)
    throw Error("INVALID_FREE_RAY_PULLBACK");
  if (cargo_support_z_max_m_ && !std::isfinite(*cargo_support_z_max_m_))
    throw Error("INVALID_CARGO_SUPPORT_Z_MAX");
  if (clock_domain_.empty() || config_digest_.empty()) throw Error("INVALID_CONFIG_IDENTITY");
  if (!structure_.model_sha256.empty() && structure_.cells.empty())
    throw Error("EMPTY_STRUCTURE_GRID");
  if ((!structure_.cells.empty() || !structure_.model_sha256.empty()) &&
      (structure_.model_sha256.size() != 64 || structure_.container_instance_id.empty()))
    throw Error("INVALID_STRUCTURE_IDENTITY");
  std::set<CellIndex> unique;
  for (const auto& index : structure_.cells)
    if (!domain_->active(index) || !unique.insert(index).second)
      throw Error("INVALID_STRUCTURE_CELL");
}
SnapshotIdentity ObservationStore::identity_unlocked() const {
  return {epoch_, map_revision_, observed_revision_, last_integrated_stamp_ns_,
          domain_->descriptor().geometry_hash, config_digest_, clock_domain_,
          initialization_id_, declared_by_, initialization_stamp_ns_, verified_empty_sha256_};
}

void ObservationStore::set_evidence_cells(const std::vector<CellIndex>& cells) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (integrated_ || cells.size()>4096) throw Error("EVIDENCE_CELLS_STARTUP_ONLY_BOUNDED");
  std::set<CellIndex> unique;
  for (const auto& cell:cells)
    if (!domain_->active(cell) || !unique.insert(cell).second) throw Error("INVALID_EVIDENCE_CELL");
  evidence_cells_=std::move(unique);
}

UpdateReceipt ObservationStore::integrate(const OpticalObservation& observation, ProfileMode profile_mode) {
  const auto start = Clock::now();
  UpdateReceipt receipt;
  OccupancyDiagnostic diagnostic(profile_mode);
  auto publish = [&] {
    receipt.identity = identity_unlocked();
    receipt.total_ms = milliseconds(start, Clock::now());
    diagnostic.finish(receipt.total_ms);
    receipt.profile = diagnostic.report();
  };
  std::unique_lock<std::mutex> lock(mutex_, std::defer_lock);
  { auto span = diagnostic.span(ProfileStage::LockWait); lock.lock(); }
  if (lock_probe_) lock_probe_();
  ++received_;
  receipt.sensor_id = observation.identity.sensor_id;
  receipt.observation_id = observation.identity.observation_id;
  receipt.input_stamp_ns = observation.identity.stamp_ns;
  receipt.raw_points = observation.points_m.size();
  interface_trace_event("integrate_start", receipt.observation_id.c_str(), "", "writer");
  struct TraceEnd {
    const UpdateReceipt* receipt;
    ~TraceEnd() {
      interface_trace_event("integrate_end", receipt->observation_id.c_str(),
                            receipt->status.c_str(), "writer");
    }
  } trace_end{&receipt};
  try {
    const auto& id = observation.identity;
    { auto span = diagnostic.span(ProfileStage::Validation);
      if (id.epoch != epoch_) throw Error("EPOCH_MISMATCH");
      if (lidar_ray_policy_ == RayPolicy::BoundedSurface && !observation.lidar_xyz)
        throw Error("BOUNDED_SURFACE_REQUIRES_LIDAR");
      if (initialization_stamp_ns_ && id.stamp_ns < initialization_stamp_ns_)
        throw Error("OBSERVATION_PREDATES_INITIALIZATION");
      if (id.geometry_hash != domain_->descriptor().geometry_hash) throw Error("GEOMETRY_MISMATCH");
      if (id.clock_domain != clock_domain_) throw Error("CLOCK_DOMAIN_MISMATCH");
      observation.uld_from_optical.validate(id.stamp_ns);
    }
    std::string digest;
    { auto span = diagnostic.span(ProfileStage::Fingerprint); digest = observation_fingerprint(observation); }
    const auto dedup_key = std::make_pair(id.sensor_id, id.observation_id);
    bool duplicate = false;
    { auto span = diagnostic.span(ProfileStage::Dedup);
      const auto prior = fingerprints_.find(dedup_key);
      if (prior != fingerprints_.end()) {
        if (prior->second != digest) throw Error("CONFLICT");
        duplicate = true;
      }
      if (!duplicate) {
        const auto last = sensor_stamps_.find(id.sensor_id);
        if (last != sensor_stamps_.end() && id.stamp_ns <= last->second) throw Error("OUT_OF_ORDER");
      }
    }
    if (duplicate) {
      ++duplicates_; receipt.status = "ALREADY_PROCESSED";
      publish();
      return receipt;
    }
    FilterResult filtered;
    std::vector<std::uint8_t> structure_terminal;
    if (!observation.structure_terminal.empty() &&
        (!observation.lidar_xyz || observation.structure_terminal.size() != observation.points_m.size()))
      throw Error("INVALID_STRUCTURE_TERMINALS");
    for (auto label : observation.structure_terminal)
      if (label > 1) throw Error("INVALID_STRUCTURE_TERMINAL");
    { auto span = diagnostic.span(ProfileStage::DepthFilter);
      if (observation.lidar_xyz) {
        filtered.raw_count = observation.points_m.size();
        for (std::size_t i = 0; i < observation.points_m.size(); ++i) {
          const auto& p = observation.points_m[i];
          if (finite(p) && (p.x != 0 || p.y != 0 || p.z != 0)) {
            filtered.optical_points.push_back(p);
            if (!observation.structure_terminal.empty()) {
              if (observation.structure_terminal[i] > 1) throw Error("INVALID_STRUCTURE_TERMINAL");
              structure_terminal.push_back(observation.structure_terminal[i]);
            }
          }
        }
      } else filtered = preprocessor_.prepare(observation.points_m); }
    UldObservation frame;
    { auto span = diagnostic.span(ProfileStage::Transform);
      frame = UldFrameAdapter::transform(id, filtered, observation.uld_from_optical); }
    receipt.accepted_points = frame.points.size();
    // Container Z is known only after the acquisition transform. A ceiling
    // return at or above the configured plane is a structure terminal: the
    // ray remains, and that endpoint does not become occupied cargo.
    if (observation.lidar_xyz && cargo_support_z_max_m_) {
      if (structure_terminal.empty()) structure_terminal.assign(frame.points.size(), 0);
      if (structure_terminal.size() != frame.points.size())
        throw Error("INVALID_STRUCTURE_TERMINALS");
      const double limit = *cargo_support_z_max_m_;
      for (std::size_t i = 0; i < frame.points.size(); ++i)
        if (frame.points[i].z >= limit) structure_terminal[i] = 1;
    }
    const auto prepared_points = Clock::now();
    receipt.preprocessing_ms = milliseconds(start, prepared_points);
    if (frame.points.empty()) throw Error("NO_VALID_POINTS");

    OccupancyScan scan;
    const double pullback_m = observation.lidar_xyz
        ? std::max(free_ray_pullback_m_, lidar_free_ray_pullback_m_)
        : free_ray_pullback_m_;
    grid_.collect(scan, frame.origin, frame.points, *domain_,
                  OccupancyScanOptions{discretize_endpoints_,
                                       structure_terminal.empty() ? nullptr : &structure_terminal,
                                       pullback_m,
                                       observation.lidar_xyz && lidar_local_surface_,
                                       lidar_ray_policy_, lidar_floor_range_error_m_},
                  diagnostic);
    receipt.free_keys = scan.free_cells.size();
    receipt.hit_keys = scan.occupied_cells.size();
    const auto prepared = Clock::now();
    receipt.preparation_ms = milliseconds(prepared_points, prepared);
    { auto fusion_scope = diagnostic.span(ProfileStage::Fusion);
      // The mutation vector and the batch outlive both coarse intervals. Their
      // destructors stay inside ProfileStage::Fusion and outside ApplyBatch and
      // BlockBatch. receipt.fusion_ms is sampled later and still includes
      // Finalization; this scope does not redefine that field.
      std::vector<OccupancyMutation> mutations;
      std::optional<BlockUpdateBatch> batch;
      {
        auto apply_batch = diagnostic.fusion_span(FusionPhase::ApplyBatch);
        mutations = grid_.apply(scan, diagnostic);
      }
      if (elevation_stats_.enabled)
        grid_.update_elevation(frame, *domain_, structure_terminal,
            observation.lidar_xyz ? lidar_floor_range_error_m_ : 0., scan, mutations);
      if (diagnostic.enabled()) {
        diagnostic.record_mutation_storage(mutations.size(), mutations.capacity(),
                                           sizeof(OccupancyMutation));
      }
      {
        auto block_batch = diagnostic.fusion_span(FusionPhase::BlockBatch);
        batch.emplace(BlockLayout(domain_->shape()), blocks_, diagnostic);
        for (const auto& change : mutations) {
          if (!receipt.evidence_incomplete && !evidence_cells_.empty() && evidence_cells_.count(change.index)) {
            try { receipt.evidence_mutations.push_back(change); }
            catch (...) { receipt.evidence_incomplete=true; receipt.evidence_mutations.clear(); }
          }
          auto block_span = diagnostic.detail(ProfileStage::BlockMaintenance);
          ++receipt.changed_keys;
          if (!change.existed || change.old_occupied != change.occupied)
            ++receipt.occupancy_changed_keys;
          if (!change.existed && initialization_id_.empty()) ++known_cells_;
          if (!cargo_geometry_.empty()) {
            if (change.occupied) cargo_free_since_.erase(change.index);
            else if (!change.existed || change.old_occupied)
              cargo_free_since_[change.index] = id.stamp_ns;
          }
          batch->write(change.index, CellValue{change.new_log_odds, change.occupied});
        }
        batch->commit(blocks_);
        receipt.rebuilt_blocks = batch->touched_blocks();
      }
    }
    { auto final_span = diagnostic.span(ProfileStage::Finalization);
      if (receipt.changed_keys) ++map_revision_;
      ++observed_revision_; ++integrated_;
      last_integrated_stamp_ns_ = std::max(last_integrated_stamp_ns_, id.stamp_ns);
      sensor_stamps_[id.sensor_id] = id.stamp_ns;
      fingerprints_[dedup_key] = digest; fingerprint_order_.push_back(dedup_key);
      if (fingerprint_order_.size() > 4096) {
        fingerprints_.erase(fingerprint_order_.front()); fingerprint_order_.pop_front();
      }
      // Saturated hits can refresh the measured height without changing log odds.
      if (receipt.changed_keys || (receipt.hit_keys &&
          (elevation_stats_.enabled || ray_evidence::surface(lidar_ray_policy_))))
        cached_snapshot_.reset();
      else if (cached_snapshot_) cached_snapshot_ = cached_snapshot_->with_identity(identity_unlocked());
      receipt.status = "INTEGRATED";
    }
    receipt.fusion_ms = milliseconds(prepared, Clock::now());
    // Release stays inside total_ms. Moving it past publish() would drop it from the receipt clock.
    scan.free_cells.clear();
    scan.occupied_cells.clear();
  } catch (const Error& error) {
    ++rejected_; receipt.status = error.what();
  }
  publish();
  return receipt;
}

std::shared_ptr<const Snapshot> ObservationStore::snapshot(std::int64_t now_ns) {
  return snapshot_at([now_ns] { return now_ns; }).snapshot;
}
SnapshotRead ObservationStore::snapshot_at(const std::function<std::int64_t()>& read_clock) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now_ns = read_clock();
  return {snapshot_unlocked(now_ns), now_ns};
}
std::shared_ptr<const Snapshot> ObservationStore::try_snapshot(std::int64_t now_ns) {
  auto result = try_snapshot_at([now_ns] { return now_ns; });
  return result ? result->snapshot : nullptr;
}
std::optional<SnapshotRead> ObservationStore::try_snapshot_at(
    const std::function<std::int64_t()>& read_clock) {
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) return std::nullopt;
  const auto now_ns = read_clock();
  return SnapshotRead{snapshot_unlocked(now_ns), now_ns};
}
std::shared_ptr<const Snapshot> ObservationStore::snapshot_unlocked(std::int64_t now_ns) {
  if (!active_verifications_.empty() && now_ns <= 0) throw Error("VERIFICATION_QUERY_TIME_REQUIRED");
  if (now_ns > 0) expire_verified_unlocked(now_ns);
  if (!last_integrated_stamp_ns_ && initialization_id_.empty()) throw Error("NO_DATA");
  if (cached_snapshot_) return cached_snapshot_;
  std::vector<CargoGeometry> cargo;
  std::vector<std::string> records;
  for(const auto& entry:cargo_geometry_) {cargo.push_back(entry.second);records.push_back(entry.second.record_json);}
  std::vector<std::uint32_t> cargo_sensor_free;
  auto blocks = compose_cargo_geometry(*domain_, composed_blocks_unlocked(), cargo, &cargo_sensor_free);
  std::vector<double> measured;
  if (!grid_.measured_z().empty()) {
    const auto shape = domain_->shape();
    measured.assign(
        static_cast<std::size_t>(shape.x) * shape.y, std::numeric_limits<double>::quiet_NaN());
    for (const auto& [key, height] : grid_.measured_z()) {
      const auto index = cell_index_from_key(key);
      if (!domain_->active(index)) continue;
      auto& top = measured.at(static_cast<std::size_t>(index.y) * shape.x + index.x);
      if (std::isnan(top) || height > top) top = height;
    }
  }
  auto result = std::make_shared<const Snapshot>(identity_unlocked(), domain_, std::move(blocks),
      nullptr, std::move(records), std::move(cargo_sensor_free), std::move(measured),
      grid_.elevation());
  cached_snapshot_ = result;
  return result;
}
std::shared_ptr<const Snapshot> ObservationStore::retained_snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return cached_snapshot_;
}
std::uint64_t ObservationStore::published_epoch() const {
  return published_epoch_.load(std::memory_order_acquire);
}
void ObservationStore::collect_blocks(std::vector<std::shared_ptr<const CellBlock>>& out) const {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& entry : blocks_) out.push_back(entry.second);
}
std::uint64_t ObservationStore::directory_entries() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return blocks_.size();
}
void ObservationStore::set_lock_probe_for_test(std::function<void()> probe) {
  std::lock_guard<std::mutex> lock(mutex_);
  lock_probe_ = std::move(probe);
}
Diagnostics ObservationStore::diagnostics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return {identity_unlocked(), grid_.nodeCount(), known_cells_, blocks_.size(), grid_.memoryUsage(),
          received_, integrated_, rejected_, duplicates_, full_serializations_};
}
std::uint64_t ObservationStore::reset(std::uint64_t expected_epoch) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (epoch_ != expected_epoch) throw Error("EPOCH_MISMATCH");
  if (!cargo_geometry_.empty()) throw Error("CARGO_ACTIVE_RESET_REFUSED");
  // Occupancy accounting: the registry nodes are released here; the blocks
  // they referenced release themselves wherever their last owner drops.
  AllocationTotals::instance().subtract(
      "block_directory_nodes",
      static_cast<std::uint64_t>(blocks_.size())
          * map_node_bytes<BlockRegistry::value_type>());
  grid_.reset();
  ++epoch_; map_revision_ = observed_revision_ = 0; last_integrated_stamp_ns_ = 0;
  published_epoch_.store(epoch_, std::memory_order_release);
  known_cells_ = 0; blocks_.clear(); cached_snapshot_.reset();
  cargo_geometry_.clear(); cargo_events_.clear(); cargo_free_since_.clear();
  initialization_id_.clear(); declared_by_.clear(); initialization_stamp_ns_ = 0;
  active_verifications_.clear(); verified_cells_.clear(); invalidated_verification_cells_.clear();
  verified_empty_sha256_.clear();
  sensor_stamps_.clear(); fingerprints_.clear(); fingerprint_order_.clear();
  return epoch_;
}
Checkpoint ObservationStore::checkpoint() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (lidar_ray_policy_ != RayPolicy::Recorded) throw Error("RAY_POLICY_CHECKPOINT_UNSUPPORTED");
  if (!cargo_geometry_.empty()) throw Error("CARGO_GEOMETRY_CHECKPOINT_UNSUPPORTED");
  ++full_serializations_;
  Checkpoint result{identity_unlocked(), grid_.serialize(), sensor_stamps_, fingerprints_, fingerprint_order_};
  for (const auto& entry : verification_history_) result.verification_history.push_back(entry.second);
  return result;
}
std::uint64_t ObservationStore::restore(const Checkpoint& checkpoint, std::uint64_t expected_epoch) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (lidar_ray_policy_ != RayPolicy::Recorded) throw Error("RAY_POLICY_CHECKPOINT_UNSUPPORTED");
  if (!cargo_geometry_.empty()) throw Error("CARGO_GEOMETRY_RESTORE_ACTIVE_OBJECTS");
  if (expected_epoch != epoch_) throw Error("EPOCH_MISMATCH");
  const auto& id = checkpoint.identity;
  if (id.geometry_hash != domain_->descriptor().geometry_hash || id.config_digest != config_digest_ ||
      id.clock_domain != clock_domain_ || checkpoint.fingerprints.size() > 4096 ||
      checkpoint.fingerprints.size() != checkpoint.fingerprint_order.size() ||
      id.last_integrated_stamp_ns < 0 ||
      (id.initialization_id.empty() != id.declared_by.empty()) ||
      (id.initialization_id.empty() ? id.initialization_stamp_ns != 0 : id.initialization_stamp_ns <= 0)) throw Error("CHECKPOINT_IDENTITY_MISMATCH");
  std::set<std::pair<std::string, std::string>> seen;
  for (const auto& key : checkpoint.fingerprint_order)
    if (!checkpoint.fingerprints.count(key) || !seen.insert(key).second)
      throw Error("INVALID_CHECKPOINT_DEDUP");
  for (const auto& sensor : checkpoint.sensor_stamps)
    if (sensor.first.empty() || sensor.second <= 0 || sensor.second > id.last_integrated_stamp_ns)
      throw Error("INVALID_CHECKPOINT_STAMP");
  if (checkpoint.verification_history.size() > 1024) throw Error("VERIFICATION_RECORD_LIMIT");
  auto history = verification_history_;
  std::set<std::string> checkpoint_ids;
  for (const auto& record : checkpoint.verification_history) {
    // Historical records need not match the CURRENT deployment identity or be
    // unexpired. They are audit/tombstones only, never restored authorization.
    const auto a = record.begin_container, b = record.end_container;
    if (!checkpoint_ids.insert(record.verification_id).second || record.verification_id.size() > 256 ||
        record.source_sha256.size() != 64 || record.calibration_sha256.size() != 64 ||
        record.acquired_stamp_ns <= 0 || record.expires_stamp_ns <= record.acquired_stamp_ns ||
        record.clock_domain != "ros" || !finite(a) || !finite(b) ||
        !std::isfinite(record.uncertainty_m) || record.uncertainty_m < 0 ||
        a.x >= b.x || a.y >= b.y || a.z >= b.z)
      throw Error("INVALID_CHECKPOINT_VERIFICATION");
    const auto prior = history.find(record.verification_id);
    if (record.verification_id.empty() || (prior != history.end() &&
        verification_digest(prior->second) != verification_digest(record)))
      throw Error("INVALID_CHECKPOINT_VERIFICATION");
    history.emplace(record.verification_id, record);
  }
  if (history.size() > 1024) throw Error("VERIFICATION_RECORD_LIMIT");
  // Read, expand, and validate on a temporary grid. A bad leaf must not replace live state.
  auto candidate = OccupancyGrid::fromCheckpointBytes(
      checkpoint.tree_bytes, domain_->resolution(), grid_.model_config());
  candidate.validateLeaves(*domain_);
  candidate.configure_elevation(*domain_, elevation_stats_);
  std::size_t known = 0;
  BlockRegistry published = id.initialization_id.empty() ? BlockRegistry{} : initial_empty_blocks(*domain_, known);
  OccupancyDiagnostic rebuild(ProfileMode::Off);
  BlockUpdateBatch batch(BlockLayout(domain_->shape()), published, rebuild);
  candidate.forEachLeaf([&](CellIndex index, float log_odds) {
    batch.write(index, CellValue{log_odds, candidate.occupied(index)});
    if (id.initialization_id.empty()) ++known;
  });
  batch.commit(published);
  if (verification_history_sink_ && !history.empty()) {
    std::vector<VerifiedEmptyRegion> durable;
    for (const auto& entry : history) durable.push_back(entry.second);
    verification_history_sink_(durable);
  }
  grid_ = std::move(candidate);
  blocks_ = std::move(published);
  verification_history_ = std::move(history);
  active_verifications_.clear(); verified_cells_.clear(); invalidated_verification_cells_.clear();
  verified_empty_sha256_.clear();
  known_cells_ = known;
  ++epoch_; map_revision_ = id.map_revision; observed_revision_ = id.observed_revision;
  published_epoch_.store(epoch_, std::memory_order_release);
  last_integrated_stamp_ns_ = id.last_integrated_stamp_ns;
  initialization_id_ = id.initialization_id; declared_by_ = id.declared_by;
  initialization_stamp_ns_ = id.initialization_stamp_ns;
  initialization_used_ = initialization_used_ || !initialization_id_.empty();
  sensor_stamps_ = checkpoint.sensor_stamps;
  // Payload fingerprints contain their original epoch. Restored timestamps still
  // reject stale observations; tokens and old-epoch duplicates are never revived.
  fingerprints_.clear(); fingerprint_order_.clear();
  cached_snapshot_.reset();
  return epoch_;
}
}  // namespace uld_occ_observer
