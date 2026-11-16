# 2026-11-16 -- call-route-consolidation

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6.1-sol
- kind: subtask
- parent: CALL-ROUTE-20261116
- subtask: IMPLEMENT
- depends_on: none
- revision: faef8b36
- generation: 1
- plan_revision: faef8b36
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-16 18:04 -- codex/gpt-6.1-sol

Implement approved S0-S5 call route consolidation on isolated branch; preserve foreign changes, record each acceptance unit and integration evidence.

## Pointers

- `docs/plans/CALL_ROUTE_CONSOLIDATION_20261116.md`

## Open

- Implement approved S0-S5 call route consolidation on isolated branch; preserve foreign changes, record each acceptance unit and integration evidence.

## Claim -- eng/codex -- 2026-11-16 18:04 -- codex/gpt-6.1-sol

- started_at: 2026-11-16T18:04:16+08:00
- claimed_generation: 1
- claimed_plan_revision: faef8b36
- claimed_dependencies: none


## Reply -- eng/codex -- 2026-11-16 18:48 -- codex/gpt-6.1-sol

User confirmed phased independent pickup: unloaded incoming joint planning;
after attachment use actual AttachmentGeometry and current O/full scene for
loaded departure; retry reverse shares the planning core and does not enter
packing orchestration. Implementing this clarification in BuildMotionSequenceV2.
Existing initial-support departure policy is reused, without margin changes.

Partial commits: `cffc2c23` shared canonical geometry; `a2fdf8ce` actual-grasp
placement admission and map binding. Shared geometry 91 tests passed; selected
bound-admission integration 82 tests passed; production closure build01 passed.
S3/S4 and whole-model acceptance remain open; no completion claim.

## Reply -- eng/codex -- 2026-11-16 19:57 -- codex/gpt-6.1-sol

build04 complete-model O/Depth three-box run passed once; third box naturally
stacked, no forced stack request. Three COMPLETE results have terminal motion
and no remaining payload. Owned sim stopped, residuals empty. Exact driver CDR,
map/scene/native boundaries, bounded sensor bag and physical reference retained
under `three_box01/`. This does not close physical-envelope coverage or hardware
qualification.

Select/Probe source gaps are now addressed through shared read-only O/full-scene
core modules and extended provenance fields. Explicit hardware packing and
read-only diagnostic entries are implemented. 273 selected regression tests and
8 core tests pass. Remaining: G2 matrix, actual all-profile R1/R2 witnesses and
final stable build/integration; lifecycle remains open.
