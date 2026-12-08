# 2026-12-08 -- Unified collision tolerance

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: COLLISION-POLICY-20261208
- subtask: IMPLEMENT
- depends_on: none
- revision: d1bde61ea62ffd7ad7ee1d7c684203bd0af1fff7
- generation: 1
- plan_revision: user-1mm-rules-audit-20261208
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-12-08 16:40 -- codex/gpt-6

Implement user-authorized 0.001m geometric penetration tolerance with shared policy and inventory of active admission/local/connection/postprocess/certification gates. Preserve joint/FK/constraint tolerances, unknown semantics, map writes and support ownership; numerical collision tolerance is distinct from physical force permission. Research public collision/contact control patterns. Isolate from other agents' dirty changes. No live simulation required for implementation qualification; do not claim full-chain production qualification.

Acceptance: finite depth<=0.001 allowed; >0.001, NaN/unknown collision evidence rejected; mixed shallow/deep contacts cannot hide deep contacts; explicit support/ACM permissions preserved; same boundary verdict across native adapters. Synthetic MoveIt collision controls and Python geometry threshold controls including rotated boxes, conservative unknown handling and unchanged provenance checks must pass. Build all changed native targets against installed ROS/MoveIt. Preserve logs and original failures under docs/status/evidence/collision_policy_1mm/20261208. Identify any gates not updated and avoid claiming complete uniformity if outstanding. Frozen archived corner geometry must be evaluated with old/new criterion, with no current-scene execution authorization. Commit only owned edits. Record exact revision/build identities and test results, research citations and limitations.

## Open

- Implement, test, document and commit the shared 1mm policy and check inventory.
## Claim -- eng/codex -- 2026-12-08 15:51 -- codex/gpt-6

- started_at: 2026-12-08T15:51:47+08:00
- claimed_generation: 1
- claimed_plan_revision: user-1mm-rules-audit-20261208
- claimed_dependencies: none

## Result -- eng/codex -- 2026-12-08 16:10 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-12-08T16:10:17+08:00
- revision: c522345edbb192c0f0c1b3fd2d7cbedc4f46f97c
- tests: 108 installed Python controls, 10 native chain controls and native contact-policy controls passed; archived failed certificates 5/5 now valid; no motion
- summary: Implemented shared 1mm geometric contact policy and explicit gate inventory; isolated build verified, primary install not switched; force-contact control remains separate.
- evidence: docs/status/evidence/collision_policy_1mm/20261208
- evidence: docs/agents/eng/2026-12-08_1645_collision-policy-1mm.md

