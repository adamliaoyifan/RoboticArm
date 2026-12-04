# 2026-11-11 -- Dense fixture G3 exact mesh clearance and original 1 ms physics

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: ULD-UPPER-LAYER-20261110
- subtask: ALIGNED-SCENE-G1
- depends_on: none
- revision: f0b46209
- generation: 3
- plan_revision: f0b46209
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 17:25 -- codex/gpt-6

Exact plan is V1 section 10 G3. Final 24 dynamic boxes fill 90.6886% of lower canonical hull; X [-.730,.720], positive Y <=.920 clears measured ribs. 1 ms physics, wall max300s, 5 s settling thresholds unchanged. Settling_07 captured at prior commit plus hashed source snapshot, now matches f0b46209 scene/check_scene code exactly. 17 tests pass. Full stack uses worktree/install; preserve failed startup measurement log and verify actual elfin_arm_controller service. No upper placement execution. Evidence primary only.

## Pointers

- `/tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md`

## Open

- Close final scene at f0b46209: preserve G1/G2 failures, verify exact mesh nonintersection, unchanged settling thresholds and full S20/MoveIt startup.

## Claim -- eng/codex -- 2026-11-11 17:26 -- codex/gpt-6

- started_at: 2026-11-11T17:26:28+08:00
- claimed_generation: 3
- claimed_plan_revision: f0b46209
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-11 17:40 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T17:40:27+08:00
- revision: badb77ac7d25ec27e71a25af17b41af4f8a0d572
- tests: 17 unittest passes; SDF Valid; 5s settling within unchanged gates; S20/controllers/MoveIt plus exactly one advancing clock verified; both stacks stopped.
- summary: Dense aligned scene ready: 24 dynamic boxes, 90.7% lower fill, 28cm top clearance, mesh guard and gravity/startup gates pass; no upper-place motion implemented.
- evidence: docs/status/evidence/uld_upper_layer_scene/g1_20261111/summary.md
- evidence: docs/status/evidence/uld_upper_layer_scene/g1_20261111/final_revision_binding.json

