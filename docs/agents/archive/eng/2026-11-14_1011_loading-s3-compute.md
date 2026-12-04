# 2026-11-14 -- Shared production ComputePlacement inputs

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-COMPUTE
- base_revision: fcf1bf0c968b8aa8d58e46528425fc4c767f008e
- started_at: 2026-11-14T10:11:22.389254+08:00
- completed_at: 2026-11-14T11:45:13.697575+08:00

## Summary

Replace duplicated G production paging and O branch with common admitted native
snapshot inputs; retain full parent scope and later prepare/runtime integration.

## Requirement

- docs/plans/LOADING_S3_COMPUTE_20261114.md; full volume, native origin, explicit
  provenance, no topic fallback, native1cm G read evidence before readiness claim.

## Changed

Shared production O/G snapshot path, native-origin conversion, explicit full G
volume requirement, focused service-wait/cleanup module and authoritative G datum
export. Updated actual production/ROS/owner-launch coverage and architecture.

## Verification

build61/install61 pass; source03 and installed03 each1131testcases+2subtests,
zero failures/errors/skips;1490installed byte checks; native04/05 full1cm read
checksums/cleanup pass under diagnostic60s age. Production-default1cm Compute
freshness01/02 FAIL: unchanged source ages189.591 ->2328.301ms against1000ms.
All failed case inputs/CDRs retained. See S3_COMPUTE_PROGRESS_REPORT.md.

## Result

Open. Meaningful implementation/evidence progress, not production acceptance.
Actual default1cm service still refuses; preserve this claim and next repair the
measured repeated immutable export work without changing TTL/freshness thresholds.
Parent scope, current-code whole-model qualification and later G/O stages remain.

## Pointers

- docs/plans/LOADING_S3_COMPUTE_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/S3_COMPUTE_PROGRESS_REPORT.md
- docs/agents/discuss/2026-11-14_1011_loading-s3-compute.md
- docs/status/evidence/loading_tolerance_go/20261114/s3_compute/

## Current capability clarification -- 2026-11-14 -- codex/gpt-6

Rechecked the user's G capability/resolution/closure question against HEAD
4948368c and the current dirty source. The earlier 10:18 audit below is historical:
ComputePlacement now consumes the shared O/G snapshot port and requires complete
G volume by default. This does not complete prepare/runtime migration. Prepare
still returns no bound operation source for its G compatibility capture; runtime
constructs O, pickup-view preparation requires O, and the complete simulation
composition explicitly chooses O. Existing G integration/commit capabilities are
not absent; common raw-sensor ingress, initialization provenance and post-release
operation adoption still need integration and whole-chain verification.

Resolution remains startup-configurable through cargo_map_resolution_m; the
shared default is 0.01 m, supported configured range 0.005..0.05 m subject to
8,000,000-cell allocation. Selection in hardware_pick.launch.py is exclusive;
it is not a switch that qualifies a complete G operation. Native grid consumers
do not independently resample. No new simulator/hardware run in this audit.

Latest preserved default-native Compute blocker is read-induced acquisition age
failure (189.591 ->2328.301 ms, unchanged full source identity), not a collision.
The in-progress retained-generation dense projection repair has focused01:
37 passed in10.63 s, including8 new cache behavioral cases plus existing query
contracts/services. This does not establish a speedup, default-native Compute
success, installed qualification or a full G robot cycle; those remain pending.
The repair is currently uncommitted/unqualified source. No thresholds, geometry,
fusion, collision margins or production behavior changed by this clarification.

## Progress -- 2026-11-14T10:18:00+08:00 -- G capability audit

User requested current missing G capabilities, one-parameter resolution support,
closure blockers and optimization order. Source reviewed at unchanged
`fcf1bf0c968b8aa8d58e46528425fc4c767f008e`; foreign dirty baseline retained.
No perception/planning behavior changed and no new simulation or hardware run.

- Integrated hardware placement already resolves `cargo_map_resolution_m` once
  and sends it to G `resolution` and planner `floor_prior_resolution`. Default
  `config/cargo_grid.yaml` is 0.01 m. Startup-only: restart/new map epoch required.
  `occupancy_backend` selects one owner. This does not select a complete G
  operation runtime: that adapter and launch wiring remain incomplete.
- Shared configured range is 0.005..0.05 m, with a separate 8,000,000-cell
  allocation limit. Nominal 1.49 x 1.97 x 1.48 m volume uses 4,344,244 cells at
  1 cm and 549,450 at 2 cm; 5 mm exceeds the allocation limit. Parameter support
  is not a claim that every resolution is affordable for every hull.
- G already has dense volume export, measured-view integration, retained query
  identities and a qualified single-token full snapshot reader. The completed
  reader's 45 new cases include one actual ROS tiny-map fixture; they do not
  establish full native-1cm transport or a complete G robot cycle.
- Production ComputePlacement still calls its old `_grid_g_snapshot_compute`.
  Direct-node `volume_grid_g_cells` defaults false; integrated hardware sets
  true. The existing before probe demonstrates surface-only verifier=None and
  loss of native XY origin in typed-surface conversion. Current S3-COMPUTE is
  replacing this path; not yet implemented or accepted.
- Prepare G `_capture_map` returns `(confirmed, None, None)` and obtains volume
  separately through the legacy service. Continuation requires an O source;
  pickup-view preparation refuses non-O. Runtime constructs an O reader
  unconditionally. Complete Gazebo operation launch constructs O explicitly.
  These are source-established missing connections, not a measured G collision
  or an inherent mapping-algorithm limitation.
- G explicit-empty initialization with qualified declaration provenance, common
  sensor ingestion and G post-release adoption still need implementation or
  integration. Existing G view integration/entity commit functions must be
  adapted, not described as nonexistent. G `integrate_min_z_above_floor=0.05`
  is an input point filter requiring evidence-based review, not box spacing or
  collision inflation. Do not change it merely to fit a simulator.
- Next order remains: native-1cm full-read measurement and production Compute;
  shared prepare/execution/optional-view and release lifecycle; input/init
  parity and exclusive common launch; current-code O regression and G
  floor/floor/stack full-model evidence. Profile local reads and dense export
  before performance changes. Original G token lifetime remains 5 s: its full
  native workload is currently not_evaluated, not newly declared failed.

Source pointers: `hardware_placement_launch.py`, `cargo_grid_parameters.py`,
`cargo_grid_contract.py`, `placement_planner_node.py`, joint-operation
`prepare_node.py`, `runtime_ports.py`, `view_owner.py`, and
`luggage_gazebo/operation_launch.py`. This audit closes no runnable task.

## Progress -- 2026-11-14T11:12:00+08:00 -- committed, acceptance open

Commit `4948368c1b88b6f81e4644bacaa933d84b19152a` contains10owned files only; committed bytes match the
frozen source03 gate. Actual default native1cm Compute still fails age admission;
status remains open, completed_at pending, no completion event. Next turn keeps
the same S3-COMPUTE claim and repairs measured immutable export repetition.

## Progress -- 2026-11-14 -- dense export finite acceptance

Immutable per-generation projection/cache and exact bulk consumer validation
implemented. Source/installed each1144suitechecks pass; build62/install62 pass
with1498byte checks. Actual default native1cm Compute returns4candidates in both
profiles. Original sparse workload remains no-candidate after successful read;
evidence retained. See docs/status/evidence/loading_tolerance_go/20261114/
S3_COMPUTE_DENSE_REPORT.md and s3_dense/acceptance.json. Owned commit pending;
parent whole-operation integration/physics requirements remain open.

## Final result -- 2026-11-14 -- codex/gpt-6

Pass at6f406835027c4995ff5da0a2ed93950707ff7018, following initial Compute
commit4948368c. Committed10owned files; exact bytes equal frozen source/installed
qualification. Scope is S3-COMPUTE only; parent and later shared operation
lifecycle are not completed. Report: docs/status/evidence/loading_tolerance_go/
20261114/S3_COMPUTE_DENSE_REPORT.md; commit_proof.json binds the owned bytes.
