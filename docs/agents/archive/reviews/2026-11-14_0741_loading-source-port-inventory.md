# 2026-11-14 -- Source and lifecycle inventory for later G/O migration

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only preparation while object-level association discussion is pending.
No S3 implementation or dependency bypass:parent sequence remains O recovery
before G/O migration. Source0d85ec8e;foreign dirty files unchanged. This inventory
does not certify G/O parity or dispatch an implementation plan.

Current ownership is already luggage_mapping:planning's map_source.py/observer.py
are compatibility imports,not another implementation to extend. Shared source
class remains O-specific despite that package boundary:

- OperationMapSource.epoch is int;OperationMapSourceV2.epoch is uint64.
  Wire producer is hardcoded observer and parser refuses grid_g.
- OperationMapRefresh fixed fields omit producer because class has none;its
  current ordering and observation/time checks must survive backend generalization.
- Shared admission.normalize_epoch already supports UUID canonicalization,so
  reuse it rather than copy parsers. Read-only probe finds int17 accepted under
  grid_g and integer2**64 accepted for observer_o,contrary to documented backend
  bounds. This is helper acceptance evidence,not a production occurrence;repair
  must preserve full leading-zero UUID and reject invalid typed backend identity.
- OperationRuntimePorts constructs ObserverConfiguration/ObserverSnapshotPort
  directly;capture,content comparison,age scope,release adoption use that object.
- Prepare has a legacy G branch returning(surface,None,None),then GetCargoVolumeV2.
  Continuation explicitly requires an O source;current/latest map finalization
  is O-specific. Merely changing the launch backend cannot enable G execution.
- G dense token query exists. QueryCargoCellsDenseV2 is x-fastest0/1/2 state
  export,full native grid only;true region query remains INVALID_FILTER. Surface
  and dense must share the same token,not independent current reads.
- G MapQuery summary exposes acquisition,map_source,cargo_observed,confirmation;
  lifecycle service exposes epoch,generation,observed_revision,last-integrated,
  geometry/config/clock. Their metadata must join the same retained map identity;
  do not use newer lifecycle timestamps to restamp an older query snapshot.
- G compatibility get_volume_v2 still requires map_source=measured and confirmed,
  nonpending state;static-empty defaults are not an explicit-empty declaration.
  G baseline needs transactional explicit initialization/provenance in S4.

## Migration implications

Canonical source identity should carry producer plus backend-normalized string
epoch,not hash/truncate a G UUID into uint64. Preserve geometry/config/generation,
content and original acquisition/declaration time. Observation-only updates must
not invalidate unchanged content or refresh unseen-region age. Native resolution
must remain the map owner's grid for surface/volume and all consumers.

Keep snapshot lifecycle in luggage_mapping behind one capture/current/release/
initialization port with backend adapters;do not add backend branches throughout
trajectory execution. Common full snapshot carries source,surface,volume and
owned lease/token. Existing G instances/commit/confirmation semantics remain
backend-owned;they cannot be silently dropped to make it look like O.

Wire upgrade needs a coordinated rebuild and behavioral source/installed tests
before O regression. Preserve frozen old message definitions in evidence/reader
environment:historical CDRs with uint64 epoch cannot be decoded as the new string
schema merely by reusing the message name. This is offline replay ownership,
not a reason to expose another production v3 flow.

S3 final plan must name tests for numeric/all-digit-leading-zero UUIDs,producer
separation,metadata races,token timeout/release,reset/config/generation changes,
content vs observation-only refresh,initial declarations and unknown space.
Then O full-model regression before G execution;G explicit initialization and
post-release adoption plus its own floor/floor/stack witness belong to S4.
No new margin/default or source behavior changed by this inventory.

## Pointers

- docs/plans/LOADING_TOLERANCE_GO_EXECUTION_20261113.md
- src/luggage_mapping/luggage_mapping/{source,observer,admission,configuration}.py
- src/luggage_msgs/msg/OperationMapSourceV2.msg
- src/luggage_planning/luggage_planning/joint_operation/{prepare_node,runtime_ports}.py
- src/luggage_perception/{scripts/cargo_volume_mapper_node.py,luggage_perception/cargo_map_query_service.py,luggage_perception/occupancy_map_store.py}
- src/luggage_msgs/{srv/QueryCargoCellsDenseV2.srv,msg/CargoMapQueryIdentityV2.msg}
- docs/status/evidence/loading_tolerance_go/20261114/source_port_inventory/epoch_probe.json
