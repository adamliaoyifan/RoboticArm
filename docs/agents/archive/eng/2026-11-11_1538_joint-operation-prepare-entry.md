# 2026-11-11 -- Independent complete-operation prepare entry

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-ASSEMBLY
- base_revision: e3fb270a
- started_at: 2026-11-11T12:13:18+08:00

## Summary

Actual `/joint_operation/prepare` entry now joins measured geometry/support,
confirmed OCC, exact volume and full MoveIt snapshot; it calls the real directed
quality and three native planning/certification ports and returns a complete
certified chain. This advances the existing claimed task; production execution,
qualified atlas consumption and broader candidate coverage remain open.

## Requirement

Independent plan-only API approved by user. Keep one absolute request deadline,
actual measured normal, full footprint, exact target and full joint winding.
Never grant partial PLAN_READY or consume an unqualified historical atlas.
Recheck live source data after final asynchronous scene read before returning.

## Changed

- Typed immutable preparation inputs; lazy target-to-contact queries and real
  quality receipts feed the existing complete-operation planner.
- ROS node pins confirmation settings, actual live domain/joints, model SHA,
  geometry/map identity and volume epoch/content identity; privately retains
  unknown obstacles. No controller, attachment, vacuum or map-write ports.
- Root keeps existing solver-first and shallow fallback plus directed half turns;
  requested poses must match its bounded admitted geometry pool. Current automatic
  provider is not complete four-orientation/continuous-pose exploration.
- Optional per-candidate cap two retains the original global three attempts;
  reproduced prior deep-candidate starvation, then behavioral recovery passed.
- Snapshot/model/domain/joint/world changes, busy, deadline and capture failure
  return inactive plans. Late read-only backend futures remain owned until done.
- Installable script and plan-only launch require shared pinned model parameters.
  Runtime dependencies explicit. Closest architecture documents actual behavior
  and the incomplete orientation/atlas/execution integration.

## Verification

`preparation_native_05`: 211 passed, one older optional transport fixture skipped;
all 15 new native prepare API cases passed. Real generated RPC -> quality -> KDL
endpoint paths -> OMPL connections -> timed full-chain native certification.
Positive has six legs/two barriers; negatives cover identity/model/generation/map/
size/start/budget/absent quality, four live-input races after certification,
concurrent request refusal, capture failure and a short shared deadline. Seven
native full-chain certifications exercised, including later-discarded results.
One deterministic execution per named unit; not a statistical success-rate gate.
Three native process exit codes zero and root worker joined. No Gazebo or physical
execution. Fixture is synthetic, not S20/deploy_update or capacity/latency evidence.

Isolated CMake install passed. Installed launch argument loading passed with the
correct aggregate install setup. The first launch inspection used a nonexistent
package-level setup path and launched no process; its log is retained.

Earlier failed runs preserved: native_01 fixture attribute typo before any unit;
native_03 malformed synthetic changed-domain message was correctly rejected,
but the test wait dereferenced None and killed the synthetic owner thread. Fixed
fixture sends a correctly rehashed changed observation; no production relaxation.
All original CDR/params/quality samples/native logs remain under evidence.

## Result

Verified prepare-entry implementation at `51c2a5e0`. Broad ST-3 remains claimed/open. Atlas still explicitly unavailable;
execution endpoint/adoption, complete candidate coverage, actual deployment model
freeze and new sampling remain required. No product enablement or deploy success
claim.

## Pointers

- `docs/agents/discuss/2026-11-11_1212_joint-operation-assembly.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/preparation_native_05/`
- Earlier failures: `preparation_native_01/`, `preparation_native_03/`
- Budget reproduction: `preparation_01/baseline_branch_starvation.json`
