# 2026-11-16 -- call-route-consolidation

- status: done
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

## Reply -- eng/codex -- 2026-11-16 20:26 -- codex/gpt-6.1-sol

`341f0cc3` committed stable O-content identity fix and G2 matrix. 96 entry
units/384 controls passed; actual R1 five-profile census and R2 eight ROS calls
passed, zero effects; focused contracts 202 passed. build08 stable passed;
install08 261 checks passed. Final revision full-model O/Depth three-box run is
active under `three_box02/`, ROS_DOMAIN_ID=7, owned by this task; do not start
another Gazebo. First box prepared and executed; remaining cycles pending.
No geometry/perception/policy thresholds changed. Retained v1 IDL/history-tool
debt is explicitly listed in CALL_ROUTE_RETIREMENT_20261116.md; service retirement
is distinguished from deleting all historical wire definitions.

## Reply -- eng/codex -- 2026-11-16 20:38 -- codex/gpt-6.1-sol

Final build08/341f0cc3 autonomous three-box functional run passed once; third box
naturally stacked. Three COMPLETE/terminal/no payload results; evidence complete,
missing=[], residuals_after=[]; owned sim and bridges stopped. 202 final focused
contracts and 261 installation checks passed; R1/R2/G2 completed with their
stated scopes. No throughput/reliability benefit inferred from one run.
Physical penetration qualification remains not_evaluated because bounded
reference samples lack full depths; known envelope coverage remains separate,
following the user's functional/physical assessment decision. No hardware run.
Historical v1 IDL/offline client deletion is explicit retained debt, while
runtime endpoint retirement and isolated/production entry separation are done.
## Result -- eng/codex -- 2026-11-16 20:37 -- codex/gpt-6.1-sol

- outcome: pass
- completed_at: 2026-11-16T20:37:16+08:00
- revision: 341f0cc3c388598af86132607ec998030bc8a0ab
- tests: 202 focused contracts; G2 96 units; R1 5 profiles; R2 8 actual ROS requests; install08 261 checks; build08 final three-box functional pass
- summary: Implemented shared geometry and O/native call-route consolidation; isolated phased pickup retained; final three-box functional pass. Physical penetration qualification not_evaluated and historical IDL deletion explicitly retained as separate work; no hardware movement.
- evidence: docs/status/reviews/CALL_ROUTE_CONSOLIDATION_20261116.md
- evidence: docs/status/reviews/CALL_ROUTE_RETIREMENT_20261116.md
- evidence: docs/status/evidence/call_route_consolidation/20261116/three_box02/manifest.json
