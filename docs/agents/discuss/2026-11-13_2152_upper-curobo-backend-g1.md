# 2026-11-13 -- upper-curobo-backend-g1

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: ULD-UPPER-LAYER-20261110
- subtask: CUROBO-BACKEND
- depends_on: UPPER-PRIOR
- revision: d6e2a276e6268a295bd033a9ab80af039518ac53
- generation: 1
- plan_revision: b5afd2a0bc1f841308b599ac7769c39970bc8adb
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-13 21:52 -- codex/gpt-6

User authorizes rebase onto current master and develop cuRoboV2-Fast backend using elfin_e2e as reference. Original research worktree has active Claude physics task: do not rewrite that branch or touch its deletion state. Fork source5d0d31d79bd49ea31f0102c0c1b8d53b74952e83 to research/uld-upper-layer-curobo-g1 in /tmp/elfin_uld_upper_layer_curobo_g1 then rebase onto frozen masterd6e2a276e6268a295bd033a9ab80af039518ac53. Keep primary coordination/evidence, sole worktree plan, no extra worktree evidence. New backend is opt-in for free-joint transfers with actual start/goal, source robot/tool/payload/world geometry; preserve constrained contact/Cartesian stages and final FCL continuous/current controller checks. Default OMPL path unchanged. Explicit unavailable/invalid failures; no unsafe geometry omissions or implicit fallback that reports GPU success. Refactor at path boundary, avoid god files. Reference local elfin_e2e training/curobo_s20 and training/motion_constraints, installed arm_packing env; do not patch installed curobo or external repo. Acceptance: rebase ancestry current master frozen SHA; old source unchanged; existing research260+subsequent tests and added behavioral adapter/config/representation/failure tests pass; real GPU source-FK/start-goal and free-motion candidate measured with identity and collision recertification, no speed claims absent paired measurements. Preserve failed stage input/outputs and timing under primary docs/status/evidence/uld_upper_layer_v1/curobo_backend_g1/. No simulator or controller launch; GPU smoke bounded independently with cold/warm timing and physical scope not_evaluated. Finish scoped commits and role note. Exact development/verification details added to sole plan before implementation; no formal G12 closure.

## Open

- Rebase isolated upper development fork onto current master; implement opt-in source-bound cuRoboV2-Fast free-motion backend and verify.

## Claim -- eng/codex -- 2026-11-13 21:52 -- codex/gpt-6

- started_at: 2026-11-13T21:52:31+08:00
- claimed_generation: 1
- claimed_plan_revision: b5afd2a0bc1f841308b599ac7769c39970bc8adb
- claimed_dependencies: UPPER-PRIOR=1

## Reply -- eng/codex -- 2026-11-13 23:14 -- codex/gpt-6

User confirmed reuse of PersistentPlannerSession and deferred Python runtime setup.
Adapter/CPU implementation committed d4c88854 after master rebase and compatibility
commitccfebbd2;296/296CPU tests pass. Found1095sphere table; all15source collision
geometry groups match. Full RobotAssets bundle/input-manifest absent locally;
upstream pinned runtime and real GPU acceptance remain unevaluated. This narrows
implementation to reuse; it does not waive the original GPU/source certificate
acceptance or turn mock-owner tests into live success. See primary REPORT.md.

## Result -- eng/codex -- 2026-11-13 23:15 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-11-13T23:15:39+08:00
- tests: 296/296 CPU tests pass; retained backend GPU qualification not_evaluated
- summary: Rebased adapter committed d4c88854 and compatibility ccfebbd2; reuses PersistentPlannerSession. User deferred pinned Python runtime; complete validated RobotAssets bundle absent locally though1095row source table found and15geometry groups match. CPU implementation complete; original real GPU/source-controller acceptance remains open.
- evidence: docs/status/evidence/uld_upper_layer_v1/curobo_backend_g1/REPORT.md

