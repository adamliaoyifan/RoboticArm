#include "uld_occ_observer/observer.hpp"

namespace uld_occ_observer {
SnapshotIdentity ObservationStore::apply_cargo_geometry(std::uint64_t expected_epoch,
    const CargoGeometry& geometry, const std::string& expected_previous_digest,
    const std::string& event_id, std::uint64_t expected_map_revision, const CargoShrinkProof* proof) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(expected_epoch!=epoch_) throw Error("EPOCH_MISMATCH");
  if(geometry.object_id.empty() || geometry.record_json.empty() || geometry.measurement_identity.empty() ||
     geometry.digest.size()!=64 || !geometry.version)
    throw Error("CARGO_GEOMETRY_IDENTITY_REQUIRED");
  if(!observed_revision_) throw Error("CARGO_REQUIRES_OBSERVED_SESSION");
  if(event_id.empty()||event_id.size()>256) throw Error("CARGO_EVENT_ID_REQUIRED");
  const auto replay=cargo_events_.find(event_id);
  if(replay!=cargo_events_.end()) {
    if(replay->second!=geometry.record_json) throw Error("CARGO_EVENT_REPLAY_CONFLICT");
    const auto current=cargo_geometry_.find(geometry.object_id);
    if(current==cargo_geometry_.end() || (geometry.state_digest.empty() ? current->second.digest!=geometry.digest : current->second.state_digest!=geometry.state_digest))
      throw Error("CARGO_EVENT_SUPERSEDED");
    return identity_unlocked();
  }
  if(cargo_events_.size()>=1024) throw Error("CARGO_EVENT_RESOURCE_LIMIT");
  const auto previous=cargo_geometry_.find(geometry.object_id);
  if(previous==cargo_geometry_.end()) {
    if(!expected_previous_digest.empty()||geometry.phase!="release_pending" ||
       geometry.version!=2 || geometry.previous_digest.size()!=64)
      throw Error("INITIAL_CARGO_RELEASE_REQUIRED");
    if(cargo_geometry_.size()>=128) throw Error("CARGO_OBJECT_RESOURCE_LIMIT");
  } else {
    const bool v2 = !geometry.state_digest.empty();
    if (v2 && previous->second.operation_id != geometry.operation_id)
      throw Error("CARGO_OPERATION_OWNER_MISMATCH");
    if((v2 ? previous->second.state_digest : previous->second.digest)!=expected_previous_digest || geometry.previous_digest!=previous->second.digest ||
       geometry.version!=previous->second.version+1) throw Error("CARGO_GEOMETRY_VERSION_MISMATCH");
    if(previous->second.measurement_identity!=geometry.measurement_identity)
      throw Error("CARGO_MEASUREMENT_IDENTITY_MISMATCH");
    const bool retain=previous->second.phase=="release_pending"&&geometry.phase=="placed_retained";
    const bool qualify=previous->second.phase=="placed_retained"&&geometry.phase=="settled";
    if(qualify && (!expected_map_revision || expected_map_revision!=map_revision_))
      throw Error("SETTLED_PROOF_MAP_REVISION_CHANGED");
    if (v2 && (previous->second.nominal_identity!=geometry.nominal_identity ||
        (retain && previous->second.retained_identity!=geometry.retained_identity)))
      throw Error("UNQUALIFIED_CARGO_STATE_CHANGE");
    if (qualify && v2) {
      if (!proof) throw Error("CARGO_OWNER_SHRINK_PROOF_REQUIRED");
      verify_cargo_shrink(previous->second, geometry, *proof, *domain_, cargo_free_since_);
    }
    if(!retain&&!qualify) throw Error("CARGO_PHASE_TRANSITION_REFUSED");
    if(retain && (previous->second.dimensions.x!=geometry.dimensions.x||
        previous->second.dimensions.y!=geometry.dimensions.y||previous->second.dimensions.z!=geometry.dimensions.z||
        previous->second.container_from_collision.rotation!=geometry.container_from_collision.rotation||
        previous->second.container_from_collision.translation.x!=geometry.container_from_collision.translation.x||
        previous->second.container_from_collision.translation.y!=geometry.container_from_collision.translation.y||
        previous->second.container_from_collision.translation.z!=geometry.container_from_collision.translation.z))
      throw Error("UNQUALIFIED_CARGO_GEOMETRY_CHANGE");
  }
  // Allocate before publishing either map entry; exceptions leave the current
  // snapshot intact. The sole writer publishes geometry and revision together.
  auto next_objects=cargo_geometry_; auto next_events=cargo_events_;
  next_objects[geometry.object_id]=geometry; next_events[event_id]=geometry.record_json;
  cargo_geometry_.swap(next_objects); cargo_events_.swap(next_events);
  ++map_revision_; cached_snapshot_.reset();
  return identity_unlocked();
}
}  // namespace uld_occ_observer
