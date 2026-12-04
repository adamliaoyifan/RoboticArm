# 2026-11-13 -- loading-s2-view-motion

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-MOTION
- depends_on: S2-VIEW-PROPOSALS
- revision: 72e94988e4f74f278728e7743313ed4361983450
- generation: 1
- plan_revision: 72e94988e4f74f278728e7743313ed4361983450
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-13 17:05 -- codex/gpt-6

Prepare camera hypotheses through fixed model mount, private full scene, native IK/connection/timed certification; preserve all O/static obstacles and forbid pickup-box contacts; no execution.

## Pointers

- `docs/plans/LOADING_TOLERANCE_S2_VIEW_MOTION_20261113.md`

## Open

- Prepare camera hypotheses through fixed model mount, private full scene, native IK/connection/timed certification; preserve all O/static obstacles and forbid pickup-box contacts; no execution.

## Claim -- eng/codex -- 2026-11-13 17:05 -- codex/gpt-6

- started_at: 2026-11-13T17:05:40+08:00
- claimed_generation: 1
- claimed_plan_revision: 72e94988e4f74f278728e7743313ed4361983450
- claimed_dependencies: S2-VIEW-PROPOSALS=1


## Reply -- eng/codex -- 2026-11-13 17:30 -- codex/gpt-6

Actual native limit-control at s2_view_motion_native_03 failed: an intentionally
low certification velocity limit still issued VIEW_PATH_PREPARED. Original
model/scenes, all request/response CDR, trajectory and teardown are durable.
Source proves validate_route_node checks knot derivatives only. Its continuous
quintic interior is not bounded by zero derivatives at rest knots. Fixing shared
native interval derivative checks is necessary for this task's existing limit
acceptance, not a new perception policy or simulator-specific adjustment.
Use the installed Humble controller header's lowest-common linear/cubic/quintic
contract; preserve request limits and paths, compute polynomial extrema rather
than guessing margins. Add independent C++/Python polynomial and native failure
controls before re-running the failed gate.
## Result -- eng/codex -- 2026-11-13 17:39 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-13T17:39:33+08:00
- revision: de9a34870c2c21cc9c7c2cb92ba8daf5e0d3f75f
- tests: 87 focused tests incl131 C++/NumPy polynomial cases;7 actual view native;26 whole preparation;7 endpoint;build15;205 installed checks
- summary: Private-scene native pickup-view paths committed; actual limit-control found and repaired knot-only native certification; scoped gates pass; O owner wiring and executed observation recovery remain open.
- evidence: docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_MOTION_REPORT.md

