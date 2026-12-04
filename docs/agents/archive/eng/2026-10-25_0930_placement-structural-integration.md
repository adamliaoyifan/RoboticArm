- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PLACEMENT-GRID-LAYOUT-20261023
- subtask: STRUCTURAL-INTEGRATION
- base_revision: d1ba2e87
- plan_revision: 33ba6745
- started_at: 2026-10-25T09:16:00+08:00
- completed_at: 2026-10-25T10:45:00+08:00

## Summary

User-directed unit (2026-10-25): three integration items + conditional
n=3 closed-loop packing. Items 1-3 DELIVERED (commit 7a285eb4 on
agent/eng/placement-structural-core): (1) StructuralPayload splits the
ranking objects -- hard gates keep the conservative envelope, snug
adjacency compares the predicted NOMINAL top derived from the frozen
AttachmentGeometry (away-growth discriminating tests; size/payload
mismatch is a named error); (2) PlacementSearchSession with
start/next_batch/close -- route-failure continuation proven by a
controlled route oracle (all-structural-routes-fail must continue into
grid fallback and serve the reachable grid-only position; exhaustion
and budget cuts are terminal states, never "container full"); (3) node
wiring (structural_search parameter, default off = legacy
byte-identical) + formal full-request sampling: live service, 3 warmup
+ 30 measured, atlas on, serialization in the round trip -- P95
structural-hit 0.017/0.040/0.072 s at 0.05/0.02/0.01, forced-fallback
0.061/0.257/2.439 s, all within the 5 s P95 / 20 s max gates.

n=3 closed loop: BLOCKED by named pre-existing defects (commit
352191b3 on agent/eng/integration-prior-g1 carries the launch wiring
and sim-harness fixes; sim evidence complete). Defect A (FIXED,
harness): the 1cm OCC-crop mapper answers /cargo_map/get_stats in
~8 s under load (6 CLI probes 7.8-8.7 s; 5 cm era was sub-second), so
the driver's 5 s timeout was a guaranteed MAP_STATUS_UNAVAILABLE abort
at the first goto -- timeout raised to 30 s with bounded retries.
Defect B (OPEN, product, external): the frame-runtime readiness gate
rejects the first GoToRobotPoseV2 with PEER_LEASE_EXPIRED: readiness
deterministically (2 boots post-fix; 146+ rejected identity reports
per boot). Same gate class stopped codex's n=3 on 2026-10-23 (their
note: no cause claimed, do not rerun the gate unfixed). A legacy
(frame_runtime:=false) bypass was attempted and stopped by the
runner's own v2 heartbeat/gain gates. No ComputePlacement call was
ever reached; per-box timing and the pack-until-full condition are
N/A.

## Requirement

- User instruction 2026-10-25: items 1-3 verbatim + "完成后直接进行
  装箱测试，先进行n=3的闭环测试，如果闭环测试成功且装箱时间小于
  30s/箱，则后续进行完整装箱，直到装不进" (dispatch record
  2026-10-25_0916 with the ROS-timing and motion authorizations).

## Changed

- 7a285eb4 (structural-core worktree): placement_structural_payload.py,
  placement_search_session.py, planner node wiring, +10 tests, bench
  script.
- 352191b3 (integration-prior-g1 worktree, ff to 7a285eb4 first):
  sim_world launch args, driver get_stats resilience, n=3 structural
  runners.

## Verification

- 58 non-live + 30 hull-gates tests green (incl. live adapter/round
  trip); full-request bench 2 scenarios x 3 resolutions x 30 samples.
- 8 sim boots with full evidence; root-cause measurement for defect A.

## Result

- mixed: items 1-3 pass; the n=3 closed-loop sub-goal is BLOCKED by
  defect B (frame-runtime PEER_LEASE_EXPIRED readiness gate, external,
  pre-existing -- owner: the runtime-identity/lease subsystem). Needs
  a lease investigation or a legacy-path runner before the structural
  chain can be exercised in closed loop.

## Pointers

- docs/status/evidence/occ_owner_b1/placement_structural_g3_20261024/
  (fullrequest_bench.json, sim/REPORT.md + 8 run dirs)
- docs/agents/eng/2026-10-23_1120_release-xy-n3-attempt.md (same
  gate class, 2026-10-23)
