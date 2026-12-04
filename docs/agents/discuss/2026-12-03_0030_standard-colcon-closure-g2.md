# 2026-12-03 -- Standard colcon layout rebuild and full-cycle closure

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: regression
- parent: STANDARD-COLCON-20261203
- subtask: REBUILD-CLOSURE
- depends_on: none
- revision: a45f2ff2
- generation: 2
- plan_revision: a45f2ff2
- dispatch_ready: yes

## Summary

User directly authorizes replacing artifacts/production with standard workspace build/install/log, rebuilding the current source, full-chain simulation verification, then committing/merging/pushing only after success. Preserve other agents' primary checkout and historical outputs. Work in build/agent-worktrees/joint-packing-baseline-20261128 on refactor/workspace-layout-20261203. No algorithm/geometry/safety-policy changes. G2 additionally repairs the demonstrated driver map-consumer configuration omission, with the existing canonical collision/version checks unchanged.

## Acceptance

1. Layout behavior controls, affected production controls, source syntax and installed parity all pass; actual colcon build exits zero into build/install/log with source-before/after unchanged. Use scripts/production/build.sh and check_install.py, retaining manifests/logs.
2. Production installed rehearsal returns STARTUP_READY with no product units; at most 600 s startup work plus 90 s cleanup. Failed startup artifacts retained. No competing Gazebo stack.
3. Frozen current observer RGB-D canonical/EIT* profile: one full single-box cycle, then one original three-box workload, same default per-box budgets, no retry of scored units. All completed cycles independently confirmed by official runner/judges with complete capture and safe teardown. This is AND over four concrete units, not a reliability estimate. Full-chain failure blocks merge/push; any repair requires a new frozen generation with previous failure retained.
4. Standard install import/library provenance must hold. No source-directory imports as substitute for installed behavior. Evidence under docs/status/evidence/standard_colcon/20261203. Profile/config/input hashes, dirty diff and build source hashes retained before each experiment. One simulator, real disk reserve/collector quota unchanged.
5. After passes, commit exact tested bytes, fast-forward master only after ancestry check, push only master. Evidence remains local. Final report includes failed attempts, actual cycle outcomes and any not_evaluated scope. No claim of hardware acceptance or capacity/performance improvement.

## Commands

Use scripts/production/run.sh python3 scripts/production/test_workspace_layout.py and affected test modules; scripts/production/build.sh --evidence BUILD; run.sh python3 scripts/production/check_install.py --output CHECK; run.sh python3 scripts/production/rehearsal.py with frozen installed profile/build receipt/dependency prefix; run.sh python3 scripts/production/simulation.py --start --capture-physics --map-initialization observed-only, then --three-box, each fresh evidence directory. Driver default zero pre-pick retries. Existing production runner owns failure capture and process-group teardown.
## Post -- eng/codex -- 2026-12-03 00:15 -- codex/gpt-6

User-authorized standard colcon rebuild and full-cycle closure; acceptance and commands in thread.

## Open

- User-authorized standard colcon rebuild and full-cycle closure; acceptance and commands in thread.


## G2 failure and repair scope

G1 single_campaign/run01 executed placement in 140.86 s after 44.83 s preparation, but return_pick_ready refused CANONICAL_CARGO_REQUIRES_CANONICAL_CONSUMER. Completed count remains zero; capture_complete=true and residuals_after=[]; original raw capture preserved. Source mechanism: launch resolved operation_search_mode=canonical, prepare/executor configure their map ports accordingly, but the diagnostic driver constructs its port from only owner files/resolution, leaving canonical_geometry=false. Return scene composition already validates canonical objects against owner versions; do not bypass that check. Bind the driver's read port to the frozen launch policy, test canonical/legacy/rejected owner cases and return scene authority mismatch before rebuilding. New build, installed tests and rehearsal, then fresh single + original-three-box; original failure is not replaced.
## Post -- eng/codex -- 2026-12-03 00:34 -- codex/gpt-6

G2: bind driver map consumer to frozen canonical policy; preserve G1 failure, rebuild and validate fresh full cycles.

## Open

- G2: bind driver map consumer to frozen canonical policy; preserve G1 failure, rebuild and validate fresh full cycles.

## Claim -- eng/codex -- 2026-12-03 00:34 -- codex/gpt-6

- started_at: 2026-12-03T00:34:10+08:00
- claimed_generation: 2
- claimed_plan_revision: a45f2ff2
- claimed_dependencies: none

## Result -- eng/codex -- 2026-12-03 00:59 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-12-03T00:59:43+08:00
- summary: Standard rebuild and single full cycle passed; original-three-box failed box2 SLOTS_CAP. Conditional commit/merge/push blocked; no safety or quota changes.
- evidence: docs/status/evidence/standard_colcon/20261203/results.json
- evidence: docs/status/STANDARD_COLCON_CLOSURE_20261203.md

