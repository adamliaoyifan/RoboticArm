#include "uld_occ_observer/observer.hpp"
#include <cmath>

namespace uld_occ_observer {
void ObservationStore::bind_verification_history(const std::vector<VerifiedEmptyRegion>& records,
    VerificationHistorySink sink) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (observed_revision_ || !verification_history_.empty() || verification_history_sink_ || records.size() > 1024)
    throw Error("VERIFICATION_HISTORY_BINDING_REQUIRES_NEW_OWNER");
  std::map<std::string, VerifiedEmptyRegion> history;
  for (const auto& record : records) {
    // Validate historical source/bounds using its own acquisition time. The
    // current deployment may have changed; old records are tombstones only.
    if (record.verification_id.empty() || !history.emplace(record.verification_id, record).second ||
        record.acquired_stamp_ns <= 0 || record.expires_stamp_ns <= record.acquired_stamp_ns ||
        record.source_sha256.size() != 64 || record.clock_domain != "ros")
      throw Error("INVALID_VERIFICATION_HISTORY");
  }
  verification_history_ = std::move(history);
  verification_history_sink_ = std::move(sink);
}
BlockRegistry ObservationStore::composed_blocks_unlocked() const {
  if (verified_cells_.empty()) return compose_structure(*domain_, blocks_, structure_);
  auto combined = compose_verified_empty(*domain_, blocks_, verified_cells_, invalidated_verification_cells_);
  if (structure_.cells.empty()) return combined;
  return compose_structure(*domain_, combined, structure_);
}
SnapshotIdentity ObservationStore::apply_verified_empty(std::uint64_t expected_epoch,
    const VerifiedEmptyRegion& record, std::int64_t now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (expected_epoch != epoch_) throw Error("EPOCH_MISMATCH");
  if (!initialization_id_.empty()) throw Error("MIXED_INITIAL_CONDITION");
  // P2's entry survey precedes authorization. A claim alone must not invent an
  // integrated observation or satisfy observed-only startup qualification.
  if (!observed_revision_) throw Error("VERIFICATION_REQUIRES_OBSERVED_SESSION");
  auto cells = verified_empty_cells(*domain_, structure_, record, now_ns);
  const auto prior = verification_history_.find(record.verification_id);
  if (prior != verification_history_.end()) {
    if (verification_digest(prior->second) != verification_digest(record))
      throw Error("VERIFICATION_ID_CONFLICT");
    if (!active_verifications_.count(record.verification_id))
      throw Error("VERIFICATION_NO_LONGER_ACTIVE");
    return identity_unlocked();
  }
  if (verification_history_.size() >= 1024 || active_verifications_.size() >= 64)
    throw Error("VERIFICATION_RECORD_LIMIT");
  // All allocations precede publication: a rejected/failed transaction leaves
  // neither a replay tombstone nor a partially authorized region behind.
  auto history = verification_history_;
  auto active = active_verifications_;
  auto projected = verified_cells_;
  history.emplace(record.verification_id, record);
  active.emplace(record.verification_id, record);
  projected.emplace(record.verification_id, std::move(cells));
  auto digest = verification_authority_digest(active, invalidated_verification_cells_);
  if (verification_history_sink_) {
    std::vector<VerifiedEmptyRegion> durable;
    for (const auto& entry : history) durable.push_back(entry.second);
    // Write-ahead: an uncertain/failed durable write grants no free cells.
    verification_history_sink_(durable);
  }
  verification_history_ = std::move(history);
  active_verifications_ = std::move(active);
  verified_cells_ = std::move(projected);
  verified_empty_sha256_ = std::move(digest);
  ++map_revision_;
  cached_snapshot_.reset();
  return identity_unlocked();
}
SnapshotIdentity ObservationStore::invalidate_verified_empty(std::uint64_t expected_epoch,
    const std::string& reason, const Vec3* begin, const Vec3* end) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (expected_epoch != epoch_) throw Error("EPOCH_MISMATCH");
  if (reason.empty() || reason.size() > 256 || (begin == nullptr) != (end == nullptr))
    throw Error("INVALID_VERIFICATION_INVALIDATION");
  if (begin) {
    for (auto v : {begin->x, begin->y, begin->z, end->x, end->y, end->z})
      if (!std::isfinite(v)) throw Error("INVALID_VERIFICATION_INVALIDATION");
    if (begin->x >= end->x || begin->y >= end->y || begin->z >= end->z)
      throw Error("INVALID_VERIFICATION_INVALIDATION");
  }
  if (active_verifications_.empty()) return identity_unlocked();
  bool changed = false;
  if (!begin) {
    active_verifications_.clear(); verified_cells_.clear();
    invalidated_verification_cells_.clear(); changed = true;
    verified_empty_sha256_.clear();
  } else {
    auto candidate = invalidated_verification_cells_;
    const double half = domain_->resolution()/2;
    for (const auto& entry : verified_cells_)
      for (const auto& index : entry.second) {
        const auto center = domain_->center(index);
        if (center.x+half >= begin->x && center.y+half >= begin->y && center.z+half >= begin->z &&
            center.x-half <= end->x && center.y-half <= end->y && center.z-half <= end->z)
          changed = candidate.insert(index).second || changed;
      }
    if (changed) {
      auto digest = verification_authority_digest(active_verifications_, candidate);
      invalidated_verification_cells_ = std::move(candidate);
      verified_empty_sha256_ = std::move(digest);
    }
  }
  if (changed) { ++map_revision_; cached_snapshot_.reset(); }
  return identity_unlocked();
}
void ObservationStore::expire_verified_unlocked(std::int64_t now_ns) {
  bool needs_expiry = false;
  for (const auto& entry : active_verifications_)
    if (now_ns < entry.second.acquired_stamp_ns || now_ns >= entry.second.expires_stamp_ns) needs_expiry = true;
  if (!needs_expiry) return;
  bool changed = false;
  auto active = active_verifications_;
  for (auto it = active.begin(); it != active.end();) {
    if (now_ns < it->second.acquired_stamp_ns || now_ns >= it->second.expires_stamp_ns) {
      it = active.erase(it);
      changed = true;
    } else ++it;
  }
  if (changed) {
    auto digest = verification_authority_digest(active, invalidated_verification_cells_);
    for (const auto& entry : active_verifications_)
      if (!active.count(entry.first)) verified_cells_.erase(entry.first);
    active_verifications_ = std::move(active);
    verified_empty_sha256_ = std::move(digest);
    ++map_revision_; cached_snapshot_.reset();
  }
}
void ObservationStore::expire_verified_empty(std::int64_t now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  expire_verified_unlocked(now_ns);
}
std::vector<VerifiedEmptyRegion> ObservationStore::verification_history() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<VerifiedEmptyRegion> result;
  for (const auto& entry : verification_history_) result.push_back(entry.second);
  return result;
}
}  // namespace uld_occ_observer
