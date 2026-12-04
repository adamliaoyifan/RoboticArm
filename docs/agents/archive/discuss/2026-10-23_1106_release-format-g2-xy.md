# 2026-10-23 -- release-format-g2-xy

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: PHASE2-20261022
- subtask: RELEASE-FORMAT
- depends_on: none
- revision: dacc207d
- generation: 2
- plan_revision: a8f14d35
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-23 11:06 -- codex/gpt-6

User G2: release position acceptance XY<=5mm; Z observation only including >50mm. Preserve exact sampled evidence and run one frozen n=3 suite.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/docs/plans/RELEASE_XY_ONLY_20261023.md`

## Open

- User G2: release position acceptance XY<=5mm; Z observation only including >50mm. Preserve exact sampled evidence and run one frozen n=3 suite.

## Claim -- eng/codex -- 2026-10-23 11:07 -- codex/gpt-6

- started_at: 2026-10-23T11:07:06+08:00
- claimed_generation: 2
- claimed_plan_revision: a8f14d35
- claimed_dependencies: none

## Result -- eng/codex -- 2026-10-23 11:20 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-10-23T11:20:11+08:00
- revision: 8afbec19
- tests: 68 behavioral tests pass; build/install identity and startup rehearsal pass; one n=3 suite1 attempted/0 packed, stopped on placement_planner lease expiry during return-observe, after release and verify.
- summary: XY-only gate delivered and one frozen suite run. Product n=3 blocked by PEER_LEASE_EXPIRED placement_planner; exception-path evidence omissions explicitly marked incomplete; raw and boundary data preserved. No extra run.
- evidence: docs/status/evidence/occ_owner_b1/release_xy_only_20261023/REPORT.md

