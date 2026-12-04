# 2026-12-03 -- Planning loop deduplication implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: PLANNING-LOOP-DEDUP-20261203
- subtask: IMPLEMENT-VERIFY
- base_revision: a45f2ff2
- started_at: 2026-12-03T14:41:56+08:00
- completed_at: n/a

## Summary

Implementation committed through f9370ad9 in the isolated worktree. Installed
controls and the finite18-unit preparation matrix completed. Full historical
protocol inputs and live acceptance remain incomplete; production remains
reference. No remote push, Gazebo run or whole-cycle speedup claim.

## Requirement

- Plan dbacb1e3: preserve geometry, quotas and full suffix certification; fresh
  source/start/attachment admission on reuse; bounded same-phase prefetch.

## Changed

- Isolated tree: build/agent-worktrees/planning-loop-dedup-20261203.
- Correctness commit abdae43f: receipt-window isolation and measured stop ownership.
- fac40d32: exact request scene-key memoization and measured costs.
- 7c00ad86: fresh-lease page/private-world reuse, native witnesses and bounded
  same-phase prefetch; fresh start/source/attachment admission remains required.
- 132c3e1f: shallow key normalization, moving-frame seed protection and retained
  late read-only RPC ownership; f6ae20cb adds runtime controls and recomputation.
- f9370ad9: final report; no product change after installed build09.

## Verification

- Installed build09 and374 import/byte/asset checks passed; final product hashes
  match that build (closure01.json).
- behavior06.xml:375 passed; runtime_edges02.xml:216 passed. Suites overlap.
  Earlier fixture/wiring/padding failures remain preserved.
- native04.xml:45 real native suffix controls passed, including same-key reuse,
  start/source refusal after a hit, same-phase prefetch and barrier exclusion.
- motion02.xml:50 synthetic ROS controller/native controls passed. This does
  not prove real MoveIt stop-event delivery or physical stop latency.
- runtime_native01.xml:9 real O/scene/native controls passed across all3 modes;
  robot/observation inputs are synthetic, no actuator effects.
- preparation matrix A9/9,B9/9. Paired per-case median reduction22.48%; five
  of nine paired layouts worse, two equal, two better. No combined benefit claim.
- Actual70 recorded IK scene-key component82.74% faster, all keys equal. Full
  historical28-candidate boundary replay not_evaluated (missing phase snapshots).
- Nine native suffix requests3rounds: B9→6actualRPC; median15.509→15.217s,
  only1.88% reduction. Cadds work and no extra foreground hits; no real overlap.

## Result

- blocked for whole-plan acceptance at f9370ad9: full historical execution
  protocol gate and real stop/live gates not_evaluated; layout regressions must
  not be hidden by the preparation numeric pass. No default promotion.
- All task-owned nodes/workers stopped, no simulator started. Disk was sufficient.

## Pointers

- docs/agents/discuss/2026-12-03_1441_planning-loop-dedup.md
- docs/status/evidence/planning_loop_dedup/20261203/
- build/agent-worktrees/planning-loop-dedup-20261203/docs/plans/PLANNING_LOOP_DEDUP_20261203.md
- build/agent-worktrees/planning-loop-dedup-20261203/docs/status/PLANNING_LOOP_DEDUP_20261203.md
