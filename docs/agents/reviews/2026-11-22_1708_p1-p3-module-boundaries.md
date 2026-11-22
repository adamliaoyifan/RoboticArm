# 2026-11-22 -- P1-P3 module placement and ownership

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design review against `3adf5eb94b8c6e524d86071bee31342c94b824e7`. P1 belongs to bounded pre-pick orchestration after a qualified preparation refusal; P2 belongs to session evidence authorization before preparing the first box; P3 is shared structural input established before map initialization and collision-scene construction. They are not three sequential fallback plugins. No implementation, live run or executable handoff is authorized by this note itself.

## Current seams

- `operation_initialization.begin_initialization` currently calls all-hull InitializeEmpty or captures observed-only context. `finish_initialization` checks observation qualification.
- `operation_cycle.run_observed_cycle` delegates preparation and execution. `ObservedPickupPreparation.plan` owns detection and existing pickup-surface recovery. A container-observation policy must not be hidden inside that pickup recovery or inferred from exception text.
- `OperationMapSession` is the ROS/backend adapter; immutable `MapSnapshot` is shared read-only evidence. Neither should independently decide what space is empty.
- `uld_occ_observer/src/initial_empty.cpp` initializes all active cells and resets sensor grid state. Its current request carries no verified region or structural-model identity. It is not a suitable unchanged API for applying a partial verification record after scanning.
- `container_geometry` owns a convex seven-face hull, explicitly not arbitrary non-convex structures. Ribs need a separate structural description, not additions to the hull constants.

## P1: prepare-observe-prepare coordination

Add a focused container-observation policy beside the existing planning/joint_operation recovery contracts, with an immutable need record and explicit state transitions. It consumes a qualified refusal, exact map identity, bounded blocking-region description, current box identity and remaining task allowance. It emits a view request or a named stop, never a map write or robot command. Proposed names such as `ContainerObservationNeed` and `ContainerObservationDecision` are new design names, not existing interfaces.

At the cycle boundary, retain structured preparation results before converting terminal refusals to exceptions. The node/driver adapter executes effects using existing guarded view motion and map acquisition. The production-neutral policy must not import `luggage_gazebo`; shared geometric view selection should be extracted only when this second consumer exists, leaving startup and container-target selection as explicit policies rather than adding mode flags to a startup helper.

One task-scoped allowance covers preparation, pickup recovery and container observation; nested recovery must not replenish it. Preserve pickup/source identity across observation, reacquire stale detection/joints, release old snapshot leases before motion and certify against a fresh coherent snapshot afterwards. No speculative observation while carrying. Stop on exhausted allowance, unavailable guarded route, repeated ineffective view/region or no relevant observed gain. Current preparation evidence declaring observation deficiency NOT_ESTABLISHED is not enough to trigger this loop.

## P2: verified empty-region authorization

The session boundary obtains an immutable verification record naming container instance, scene/hull/structural model, frame, validated region, observation/operator source, acquisition time, uncertainty and invalidation conditions. Human confirmation of no cargo cannot establish absence of structure. Missing verification simply leaves the relevant area unknown under the observed-only route.

The map owner validates and applies that record atomically and idempotently while preserving sensor evidence and static blockers. `luggage_mapping` transports and decodes it; planning only reads the resulting snapshot. Do not encode a region in declaration_id, pass untyped dictionaries across modules, reset after scanning, or duplicate authorization inside each consumer. Region/provenance needs require an explicit versioned owner boundary; the current InitializeEmpty wire cannot represent them. Any wire extension must be justified by this data contract and accompanied by replay/checkpoint compatibility, rather than silently changing existing semantics.

Persist provenance and invalidation rules once at the owner. A restart, next box or repeated request must not renew authority; cargo placement/disturbance invalidates affected empty authorization. Static structure remains blocked, conflicting sensor evidence is preserved, and insufficient/invalidated authority becomes unknown rather than free. Existing validity/map identity must invalidate dependent plans when authorization changes.

## P3: authoritative structure shared by consumers

Use a small immutable structural-model module beside the description geometry authority, with deployment-owned source and transform/uncertainty identity. Retain the convex hull for enclosing-domain operations. Generate owner-side conservative structural cells and planner-side collision geometry from the same structural model; their representations may differ, but must bind the same identity and explicit conversion/margin rules.

Structure must reach both placement admission and full-arm motion checking. The sensor tree remains sensor evidence; structure cannot be erased by miss updates or counted as observed coverage. A structural blocker is not automatically a load-bearing cargo support surface. Prefer a composed snapshot at the existing owner over a second map service or a per-candidate CAD reader. Cache immutable structural conversion per model/grid identity, not per candidate. Specify nominal versus already-inflated representations to prevent unintended repeat inflation.

P3 blocks structure but does not authorize unknown cargo space as free. P2 and P3 therefore combine upstream of a coherent snapshot, without adding policy switches throughout the solver. Model/transform changes invalidate derived projections, scenes, empty verification records and dependent certificates.

## Implementation order and controls

1. Verify the already implemented startup selector before claiming new live coverage gain. Implement a qualified container-observation need and P1 bounded orchestration without waiting for a floor-cell exemption.
2. Establish the authoritative structural input and shared projection contract before enabling any P2 region that depends on structural exclusion. P2/P3 schema and offline controls can be developed together; absent deployment evidence remains absent, not filled from simulator truth.
3. Keep changes focused: no generic recovery framework, new manager, parallel map or broad file split. Share a concrete budget/identity mechanism, not the pickup/container policies themselves.
4. P1 controls: actual ROI gain, no gain, new occupied hit, guarded route refusal, stale map/detection and shared budget exhaustion. P2 controls: duplicate/restarted request, partial region, preserved sensor hit, expired/wrong instance and checkpoint recovery. P3 controls: rib inside hull blocked by placement and motion, miss cannot erase structure, zero sensor-coverage credit, rotated frames, mismatched identity and single intended margin application.

This note defines design boundaries, not a decision-complete scored acceptance contract. A later implementation task must fix workload, counts, deadlines, commands, artifacts and exact revision before dispatch.

## Pointers

- `docs/architecture/production_orchestration.md`
- `docs/architecture/real_scenario.md`
- `docs/architecture/container_geometry.md`
- `src/luggage_gazebo/luggage_gazebo/operation_initialization.py`
- `src/luggage_gazebo/luggage_gazebo/operation_cycle.py`
- `src/luggage_gazebo/luggage_gazebo/operation_pickup.py`
- `src/luggage_gazebo/luggage_gazebo/startup_view_intent.py`
- `src/luggage_mapping/luggage_mapping/session.py`
- `src/luggage_mapping/luggage_mapping/snapshot.py`
- `src/uld_occ_observer/src/initial_empty.cpp`
- `src/uld_occ_observer/srv/InitializeEmpty.srv`
- `docs/agents/reviews/2026-11-22_1704_observation-prior-options.md`
