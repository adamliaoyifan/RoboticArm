# 2026-10-02 -- ST09 A+D execution plan ready (claude-map)

- role: eng
- agent: claude-map
- model: glm-5.3
- cli: claude-code
- status: done

## Summary

Dispatch-ready execution plan for ST09-A (placement geometry & ordering) and ST09-D
(observation / async cargo map / measured attachment provider), owner
eng/claude-map/glm-5.3, base C0_HEAD `ba0505d`, per user direction 2026-10-02.
No claim attempted: both rows are `dispatch_ready: no` and ST09-A is still routed to
`codex-placement/gpt-6`. Waiting for reviews to dispatch (D: flip `dispatch_ready`;
A: rebind to claude-map, e.g. supersede+replace at generation 2).

## Plan

Execution order: **A first, then D** (sequential; one writable task per session; both
branch independently from `ba0505d`; offline/fixture only — no Gazebo, no live runs;
clean commits required). File ownership strictly per
`st09_contracts/st09_acceptance_manifest.json` `file_owners`.

### ST09-A — placement geometry & ordering

1. Worktree `implementation/st09-converge-a` from `ba0505d`; plain colcon
   (`--build-base build-st09 --install-base install-st09`, never `--symlink-install`);
   pin baseline suite failures first.
2. Fixture snapshot first (inputs are in `/tmp`): copy the rev-2 starved
   `surface_2d.json` (from `/tmp/qp_replay_run/ST09-g5-rehearsal-52/dumps/box_00_integrate/`)
   and the 24 saved slanted-wall candidates + verified violation numbers (from the QP
   replay evidence `slot_hull_violation.json`) into `tests/st09_parallel/A/fixtures/`.
3. Kernel (`container_geometry.py`, additive, no signature changes): opening datum
   `opening_center_and_inward_normal()` from the aperture (no hardcoded +X).
4. Solver (`placement_solver.py`): chamfer-aware enumeration domain clipped by
   `y_bounds_for_z_interval`; full oriented-box legality via
   `contains_oriented_box_through_aperture` BEFORE top-N truncation with named margins
   (static wall / chamfer / support contact); new fields `footprint_class`
   (0/1), `heading_theta` (theta+pi only when symmetry="pi" declared),
   `support_layer_z` (resolution-quantized), `depth_m` (dot(center - opening_center,
   inward_normal)), `verdict` (GeometryVerdict), `detail.route_clearance_m=0.0` +
   `route_not_evaluated` until B; selection ordered by the frozen
   `PlacementCandidate.sorting_key()` (layer asc -> depth desc -> route clearance desc
   -> score desc -> candidate_id); zero legal candidates + starved map ->
   `OBSERVATION_REQUIRED` + `ObservationRequirement` (footprint + aperture->slot
   corridor cells, missing cells + reasons), never BIN_FULL from corridor-only;
   unsupported support tilt -> `SUPPORT_TILT_UNSUPPORTED` (named threshold + provenance
   recorded); floor-prior rule unchanged.
5. Node (`placement_planner_node.py`): wire solver-internal legality (existing closure
   stays as belt-and-braces, reasons must agree), propagate `OBSERVATION_REQUIRED`
   reason_code (wire-compatible string, no msg changes), latched last_result gains
   observation_requirement + depth/layer/footprint diagnostics.
6. Atlas hook: unknown-inert semantics kept (frozen); annotation cannot break the
   deterministic ordering.
7. Protocol adapter in solver: `CandidateGenerator`-conformant
   `(PlanningSnapshot, payload_digest) -> (candidates, Optional[ObservationRequirement])`.
8. Tests `tests/st09_parallel/A/`: 24-candidate replay (all rejected HULL_VIOLATION,
   outcome OBSERVATION_REQUIRED, independent 444.6/463.1 mm corner-violation
   expectation within 1e-6 m); 16-case deep matrix (yaw {0,pi/2} x scene {fresh
   observed, one placed carryon} x depth {deep free, deep occupied, cannot-retreat,
   unknown}); centers/8-corners vs independent scipy <=1e-9; theta+pi gating; q/-q,
   pi/-pi equivalence; tilt + named margins; protocol conformance; >=1 healthy
   positive. Existing A-owned placement tests updated only where tied to a named
   outcome.
9. Evidence `docs/status/evidence/frame_migration/ST09-parallel-A-<rev>/`
   (`candidate_replay.json` + SUMMARY.md), clean commit, `agent_complete.sh` pass.

### ST09-D — observation, async cargo map, attachment provider

1. After A closes: claim, worktree `implementation/st09-converge-d` from `ba0505d`,
   build perception+planning, pin baselines.
2. `observation_policy.py` (new, ROS-free): ObservationRequirement + PlanningSnapshot +
   view descriptors -> at most 2 prevalidated views (portal aim + second visible
   region; policy mirror of `cargo_view_sequence.VIEW_ORDER`, no motion requests);
   per-view TF freshness (0.2 s frozen join window), visibility projection, predicted
   coverage of footprint+corridor cells; missing sensors never promote cells to
   free/support; no GT/catalog geometry.
3. `cargo_view_integration.py` (additive): frozen `ViewIntegrator.integrate_view` ->
   new immutable PlanningSnapshot (revision+1, view acquisition stamp, recomputed
   digest; same-stamp commit idempotent), acquisition joins via `select_fresh_record`
   window, named VIEW_*/MAP_* outcomes; add `surface_map_2d -> PlanningSnapshot`
   producer adapter; existing functions untouched (node/drivers/tests depend);
   async adapter for I documented, no driver edits.
4. `attachment_provider.py` (new, ROS-free core + injectable resolvers): frozen
   `AttachmentProvider` — same-stamp (skew 0) `T_tcp_box = inv(T_world_tcp) @
   T_world_box`; freeze exactly-once on attach confirmation (duplicates idempotent by
   digest); incarnation +1 per confirmed re-attach (old record INVALIDATED);
   `invalidate()` on slip (0.01 m / 0.1 rad frozen bounds), frame/calibration change,
   expiry (10 s), request/cycle change; GT / planned slot / PCA-yaw-only refused
   (`ATTACHMENT_GT_AS_MEASURED` / `ATTACHMENT_SOURCE_UNQUALIFIED`); pre-attach
   estimates only `MEASURED_PRE_ATTACH_ESTIMATE`, never route-grade.
5. Tests `tests/st09_parallel/D/`: 8 map cases (empty view / missing depth / TF stale /
   duplicate view / hash conflict / commit duplicate / partial coverage / coverage
   sufficient) x sim/deploy; 3 valid observations -> 3 traceable immutable revisions +
   duplicate integration idempotent; attachment publication/reattach/invalidation +
   wrong-time TF, missing pose, invalid source, slip, unconfirmed attach; saved-data
   replay from `box_00_integrate` aim depth/mask/camera_info (copied into test
   fixtures) cross-checked against the saved `surface_2d_aim.json`; >=1 healthy
   positive; collected>0 gate.
6. Evidence `ST09-parallel-D-<rev>/` (coverage/revision/attachment traces + SUMMARY),
   clean commit, `agent_complete.sh` pass.

## Dispatch requests to reviews

1. ST09-D (Q-20261002-5): already routed to claude-map/glm-5.3 — set `dispatch_ready: yes`.
2. ST09-A (Q-20261002-2): reroute to `to_agent: claude-map` / `to_model: glm-5.3`
   (supersede+replace at generation 2 or in-place reroute) and set `dispatch_ready: yes`.

## Pointers

- `docs/plans/frame_migration_st09_parallel_execution.md` (plan_revision `7a31fc6`)
- `docs/plans/frame_migration_st09_planner_convergence.md` (S1/4.3, 5.1, S3)
- `docs/agents/discuss/2026-10-02_1449_st09-a-placement.md`
- `docs/agents/discuss/2026-10-02_1449_st09-d-map-attachment.md`
- `st09_contracts/st09_acceptance_manifest.json` (file_owners; base `ba0505d`)
