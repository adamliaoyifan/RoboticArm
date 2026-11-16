# 2026-11-16 -- Function route consolidation and retention discussion

- role: reviews
- agent: codex
- model: gpt-6-astra
- cli: codex
- status: done

## Summary

Planning/review only, user decisions pending. No source/config/interface change. Rechecked actual calls after previous audit confused client creation with invocation. Current production-direction scope remains O+Depth; G frozen. Do not infer agreement with recommendations from elapsed time.

## Verified call paths

1. Hardware pick: hardware_pick_driver.run -> PickSession.run_request -> local build_candidate_pick_segments -> ports.probe / ports.execute_segment -> optional typed conversion -> ProbeMotionSegmentV2 / PlanMotionV2. Vacuum uses typed adapter when frame_runtime selected. TypedDriverAdapter.build_pick exists but no current caller found; v1 Build client is used for readiness. Therefore enabling frame_runtime does not migrate waypoint construction to V2 build.
2. Optional hardware place: completed pick -> HardwarePlacePlanner.plan -> conservative geometry compute_placement adapter -> ComputePlacementV2 -> nominal target conversion -> SelectPlacePathV2. It remains a separate post-pick planning path, not a pre-pick full-operation guarantee.
3. Whole operation: observed driver -> PrepareJointOperationV2 -> prepare_node._placements -> enumerate_placements/shared placement_query -> directed contact -> candidate_for_contact -> freeze_geometry -> endpoint/native local checker -> planner/aperture/connection -> certification -> retained plan. ExecuteJointOperationV2 consumes the retained plan, checks ownership/attachment/map, dispatches trajectories and vacuum barriers.
4. Shared low-level services such as CheckGraspLocalPaths and ValidateRouteV2 serve complete-operation planning and should not be retired by naming convention.

## Differences and proposed disposition (not approved)

|Area|Legacy / segmented|Whole-operation|Proposed decision|
|---|---|---|---|
|Planning scope|PickSession and separate post-pick place selection|Coupled pick/place/contact and complete trajectories before pick|One production packing mainline; isolate pick-only/debug capability|
|Waypoint build|Local candidate segments; optional V2 build helper not wired|Local checked endpoints plus connections and certification|Do not add intermediate V2 build migration unless pick-only consumer actually needs it|
|Geometry|Optional conservative adapter, multiple bare sizes|AttachmentGeometry exists, nominal placement admission still mismatched|Shared frozen geometry with explicit nominal/support and conservative/collision semantics|
|Map|Stats/surface/volume and segmented admission|Snapshot port + bound plan/revalidation|Preserve O port and source identity; keep G frozen|
|Execution|PlanMotion/V2 per segment|ExecuteJointOperationV2 + retained legs/barriers|Avoid silent segmented fallback from whole chain|
|v1 Build/Select|Registered refusal stubs|No dependency in whole operation|Retire after removing readiness/client references; no algorithm rewrite|
|v1 Plan/Vacuum/Probe|Behavior exists|Some shared process, distinct ownership|Migrate callers and isolate compatibility before deletion|
|V2 segmented APIs|Used/callable compatibility functions|Not substitutes for full-operation plan|Time-bounded compatibility versus permanent secondary route needs user decision|
|Sensing/static/native|DetectLuggage/SyncStaticScene/native services have meaningful roles|Reused with added identity/scene contracts|Keep functionality, audit contracts rather than rename by version|

## Interactive decision sequence

1. CONFIRMED by user: PrepareJointOperationV2 -> ExecuteJointOperationV2 is the sole target production packing route; retain explicitly isolated pick-only/debug capabilities. This is the target architecture, not evidence that hardware migration is complete.
2. After answer: define hardware_pick_driver as preserved pick-only adapter, or migrate its packing entry to complete operation; preserve required retry/DI0/observation/hold behaviors explicitly.
3. Define which standalone planning/diagnostic services must remain, versus transitional compatibility and refusal stubs.
4. Confirm geometry/map contract boundary and migration order; clarify that nominal physical support must not be enlarged by conservative collision geometry.
5. Freeze explicit keep/migrate/retire list, authoritative function entry per capability, source/install validation and rollout/rollback plan. Only then dispatch implementation.

## Planned review deliverables

For every retained capability: launch/profile -> caller function -> serializer -> service handler -> algorithm -> execution effect, with conditions and references. Mark definitions, registration, readiness-only clients, actual call sites and historical runtime evidence separately. Record dimensions/frame/identity/map/uncertainty and outputs. Include source/install module and IDL provenance checks and negative tests for wrong-route/fallback. Do not claim static graph proves deployed behavior.

## Pointers

- `src/luggage_planning/scripts/hardware_pick_driver.py`
- `src/luggage_planning/luggage_planning/pick/suction_pick_session.py`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py`
- `src/luggage_planning/luggage_planning/deploy/hardware_place_planning.py`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/candidates.py`
- `docs/agents/reviews/2026-11-16_1300_hardware-build-v2-call-review.md`
- `docs/agents/reviews/2026-11-16_1230_legacy-interface-review.md`

## Decision update -- 2026-11-16T17:49:40+08:00

User confirmed the sole whole-operation production packing route and isolated pick/debug tools. Next decision pending: retain hardware_pick_driver as pick-only/debug, preserving detection/candidate retry/DI0/hold/explicit release capabilities, and migrate then retire its post-pick segmented packing branch after validation; alternative is replacing the entire driver. No automatic continuation from an independently attached box into a fresh full pick-place plan. Preserving capabilities does not approve keeping their current internal call paths unchanged. No implementation authorized by this planning decision alone.

## Decision update -- 2026-11-16T17:50:21+08:00

CONFIRMED: retain hardware_pick_driver independent pickup capability; migrate and retire its post-pick segmented packing branch after validation. Keep detection, grasp candidates/retries, DI0 confirmation, payload holding and explicit release as capabilities; internals may be migrated under a later approved implementation plan. Do not automatically resume full pick-place from independently attached cargo.

PENDING decision 3: retain ComputePlacementV2 / SelectPlacePathV2 / BuildMotionSequenceV2 / ProbeMotionSegmentV2 as explicit standalone planning/diagnostic capabilities with shared geometry/map/planning core, versus retain only pickup-essential interfaces after migration. This does not claim that shared-core adapters already exist or are semantically drop-in.

PENDING decision 4: migrate callers, check external consumers, then retire behavioral v1 interfaces; transition only in explicit compatibility composition. Delete fixed-refusal Build/Select only after removing readiness/client references. Alternative: keep thin v1 adapters permanently over the unified core. No decisions inferred from unanswered questions.

## Decision update -- 2026-11-16T17:51:55+08:00

CONFIRMED decision 3: retain independent V2 planning/diagnostic capabilities (ComputePlacementV2, SelectPlacePathV2, BuildMotionSequenceV2, ProbeMotionSegmentV2), unified over common core and data contracts; no permanent separate packing policy.

CONFIRMED decision 4: behavioral v1 interfaces retire after repository/pick-tool migration validation and external-client check. During transition they belong only to explicit compatibility entry. Fixed-refusal Build/Select retire after client and readiness references are removed. No permanent dual-version maintenance.

PENDING decision 5: AttachmentGeometry as the source for per-grasp conservative collision/placement geometry, complete poses and digest; bound nominal body owns support/contact/observational semantics. Changing grasp requires rebinding and revalidation. No uncertainty-number retuning bundled into interface consolidation.

PENDING external dependency inventory: whether PLC, host apps, another workspace or external tools consume v1. Unknown is a pre-deletion audit item, not a blocker to internal review.

## Decision update -- 2026-11-16T17:58:05+08:00

CONFIRMED decision 5: AttachmentGeometry is shared per-grasp geometry; conservative envelope for spatial admission/opening/motion, nominal measured box for physical support/contact/observation. No per-consumer inflation or uncertainty-value retuning. User reports no known external v1 clients. Earlier pending entries are historical; all five boundaries are now confirmed.

Planning deliverable completed: `docs/plans/CALL_ROUTE_CONSOLIDATION_20261116.md`. Implementation remains unstarted/not dispatched. The plan covers actual-call tracing, contract/geometry alignment, shared-core V2 adapters, standalone pickup migration, staged v1 retirement, installed-runtime validation and one autonomous three-box simulation. G frozen dependencies are retained and excluded from O production, rather than removed under an O-only task.
