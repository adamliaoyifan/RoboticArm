# 2026-10-23 -- Release pose format repair and one suite

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: PHASE2-20261022
- subtask: RELEASE-FORMAT
- depends_on: none
- revision: 4061af22
- generation: 1
- plan_revision: 015a5b90
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-23 10:24 -- codex/gpt-6

User authorized format repair then one full closed-loop suite. Scope and decision-complete acceptance: /tmp/elfin-master-pack-baseline-g3/docs/plans/RELEASE_POSE_FORMAT_20261023.md at015a5b90. One n=3 suite, unchanged planning/geometry/physics, startup unscored. Shared schema-aware online/offline decoder, behavioral tests, installed identity, frozen scored revision, raw release capture and durable failure bundle required.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/docs/plans/RELEASE_POSE_FORMAT_20261023.md`

## Open

- Implement, verify and run one frozen suite; report outcome and missing evidence explicitly.
## Post -- reviews/codex -- 2026-10-23 10:24 -- codex/gpt-6

User authorized shared release pose format repair then one frozen n=3 full closed-loop suite.

## Open

- User authorized shared release pose format repair then one frozen n=3 full closed-loop suite.

## Claim -- eng/codex -- 2026-10-23 10:24 -- codex/gpt-6

- started_at: 2026-10-23T10:24:29+08:00
- claimed_generation: 1
- claimed_plan_revision: 015a5b90
- claimed_dependencies: none

## Result -- eng/codex -- 2026-10-23 10:48 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-10-23T10:48:14+08:00
- revision: 857292cb
- tests: 54 behavioral tests pass; build/install identity and startup rehearsal pass; one frozen n=3 suite:2 attempted/1 packed, box2 release mismatch51.973mm, box3 not_attempted.
- summary: Format repair delivered and one authorized suite finished; product closure blocked by release pose mismatch. Later raw sample matches declared position, supporting an unconfirmed pre-update-cache race; no threshold change or extra run.
- evidence: docs/status/evidence/occ_owner_b1/release_format_fix_20261023/REPORT.md

