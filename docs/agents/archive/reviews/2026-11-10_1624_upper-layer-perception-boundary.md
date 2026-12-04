# 2026-11-10 -- Upper-layer perception and planning boundary proposal

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Discussion only, as requested. User requires irregular real-luggage support
and no deliberate movement/rearrangement of lower luggage. Proposed scope:
reuse existing D555i RGBD acquisition/preprocessing and incoming-item pick
geometry; add a narrowly scoped local scene/support geometry output and
support-change observation as needed; implement action-specific feasibility
in packing/planning. No product code or interface was changed, no tests or
simulators were started, and no implementation dispatch was created.

## Source-established observations

- `sensor_data_pipeline.md` specifies synchronized RGB, color-aligned depth,
  intrinsics and preprocessing status, not a canonical camera cloud product.
  No new consumer may independently synchronize raw D555 streams or bypass
  the preprocessor. `SyncedObservation` is internal, not a ROS message/API.
- `DetectedLuggage.msg` carries incoming luggage dimensions, measured support
  provenance and ranked suction candidates. It does not describe arbitrary
  ULD upper support surfaces. Do not overload it with destination terrain.
- `cargo_volume_mapper.py` maintains free/occupied/unknown voxel state and
  produces surface_2d and a v2 surface contract. surface_2d clearance is
  `inner_h - surface`, even when a column still includes unknown cells;
  it is not a measured free swept-volume certificate. Its confidence strings
  include provenance values sensor/geometry, not calibrated metric errors.
- `SurfaceContractV2` carries height, valid/state/confidence, frame identity,
  geometry hash and revision. It does not encode all local contact patches,
  exact steps, per-region visibility, or mechanical support properties.
- `cargo_volume_mapper_node.py` integrates settled, stamp/revision-correlated
  cargo views from `cargo_points_untracked`. Existing public services are
  add/remove/reset/stats/integrate, not a fine-grained support-ROI query.
- `top_support_estimator.estimate_local_support` is a pickup geometry routine
  selecting a support band below an observed luggage top; it is not a generic
  multi-luggage destination surface constructor. Generic math may be reused.
- `SupportStabilityFilter` is short-window support-Z consistency, not physical
  support-load stability or a detector of individual lower luggage movement.
- `CargoInstanceTracker` tracks one current suitcase; it is not an existing
  multi-luggage support motion monitor.

## Proposed module boundaries

1. Existing acquisition, preprocessing, segmentation and incoming-box detector:
   keep interfaces. Derive local geometry from canonical synchronized products
   or already-produced measured scene clouds, not a second raw-depth pipeline.
2. Existing map owner: expose a read-only, revision-pinned ROI snapshot through
   a narrow adapter if no equivalent active query exists. Preserve one map
   owner; do not create an upper-layer-specific occupancy fusion system.
3. `local_support_geometry.py` in perception: begin as a stateless pure
   `extract_support_geometry(snapshot, roi, config)` function. Output measured
   local geometry, connected surface regions, normals, edges/steps/gaps,
   unknown coverage and measurement quality. Do not return a universal can_place
   flag or label a visible surface as mechanically load-bearing.
4. `upper_layer_candidates.py` in packing: combine local scene geometry with
   payload shape/COM envelope and allowed suction candidates to compute final
   pose, temporary handoff pose, insertion direction, contact regions and
   required grasp transform. Geometry depends on the payload; this belongs
   outside generic perception.
5. `upper_layer_motion_planner.py` in planning: full-arm/payload swept-volume
   and transition checks with stage-specific contact permissions, IK, exit
   route and action failure reasons. Ordinary and upper placement share map
   identity and universal hull/unknown rules, not downward-only action gates.
6. `support_motion_monitor.py` in perception: stateful baseline/fresh-view
   comparison over selected lower-support ROIs. Use update(data, stamp,
   frame_id)/copy_output, plain types and no ROS calls. Mask arm and target,
   use measurement-time transforms, account for visibility and view-dependent
   noise, and distinguish movement from loss of observation. A coarse fused
   static map alone may suppress the movement signal.

Names above are proposals, not existing or approved interfaces. Stateless
geometry functions do not need artificial stateful classes; temporal baseline
and tracking do need explicit state ownership. ROS wrappers stay thin.

## Proposed data contract

Read-only LocalSupportGeometry/LocalSceneSnapshot should include frame and
snapshot identity, geometry hash, map revision, source acquisition timestamps
(per-view freshness for multi-view fusion), ROI and spatial resolution,
measured surface samples or a bounded local mesh/grid, valid/unknown masks,
local normals and boundary/step descriptions, observed coverage and quality.
Expose local 3D occupied/free/unknown evidence or a same-snapshot query handle;
returning a point cloud alone must not imply the gaps between returns are free.
Geometric headroom and measured free space must be different fields/concepts.
Quality validity is explicit when uncertainty is not calibrated; do not invent
millimetric precision from a small fitting residual or finer grid.

First prototype can use plain Python inputs/outputs. A cross-process service
is needed only if an actual process boundary requires it, proposed as
GetLocalSupportGeometry with ROI, expected revision and geometry hash, returning
bounded geometry, actual identity, validity and named reasons. It is a query,
not a sensor-movement request; insufficient observation returns NEED_OBSERVATION
to the existing exploration orchestration. New messages, if approved, belong
in luggage_msgs; do not publish internal SyncedObservation.

The support monitor returns MOTION_DETECTED, NO_MOTION_OBSERVED or
NOT_OBSERVABLE plus observed ROIs, evidence timestamps and displacement/error
metrics. Lack of visible change under occlusion is not proof of no motion.
Active support monitoring with the eye-in-hand camera must be checked for
visibility in the upward/side-push poses; adding a class does not fix an
unobservable view. Physical COM, friction, compliance and bearing capacity
remain explicit operational assumptions or unmeasured quantities.

## Initial decision

Planner-only changes can implement G1-style experiments with explicit known
fixtures. For the requested real RGBD-derived irregular support and no-lower-
motion behavior, current public outputs are insufficient on their own. Prefer
small derived perception products and an observation monitor, with the main
placement/action logic in packing/planning. Audit any newer map-query work
before adding a duplicate API; this read-only inspection is of the current
primary source paths, not a certification of all other agents' branches.

## Pointers

- `docs/architecture/perception_architecture.md`
- `docs/architecture/sensor_data_pipeline.md`
- `src/luggage_msgs/msg/DetectedLuggage.msg`
- `src/luggage_msgs/msg/SurfaceContractV2.msg`
- `src/luggage_perception/luggage_perception/cargo_volume_mapper.py`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py`
- `src/luggage_perception/luggage_perception/top_support_estimator.py`
- `src/luggage_perception/luggage_perception/cargo_instance_tracker.py`
- `docs/agents/reviews/2026-11-10_1613_uld-upper-layer-selection-discussion.md`

## Verification

Read-only source inspection and proposal note only. Shared diff and agent
contract checks are compared to the previously preserved diagnostics under
`docs/status/evidence/uld_upper_layer_feasibility/g1_development/`; no claim
of global contract compliance or runtime behavior validation is made.
