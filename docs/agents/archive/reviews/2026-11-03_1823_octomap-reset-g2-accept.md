# 2026-11-03 -- Reset gen2 bounded acceptance and integration dispatch

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Accept gen2 correction of the two defects documented in the 1753 review at ae363955001a01b2aa8f2d670a5e5783cc5c90ec. Both real planner callbacks now retain the admission token across calculation and present it at commit. The three original injected judge counterexamples are rejected and score_g2 independently rejudges pass. This accepts implementation qualification and opens the planned integration task; it does not certify P/H/L/R performance or full production motion. The original c95068934bdcaafbc2b80db7e717c4dfe1c8e013 contract remains binding.

## Verification

- Worktree /tmp/elfin-occ-reset-g1 clean at ae363955.
- Source /opt/ros/humble/setup.bash and worktree install/local_setup.bash; set PYTHONPATH to worktree src/luggage_description, src/luggage_packing, src/luggage_planning plus existing value; PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/luggage_packing/test/test_placement_admission.py src/luggage_packing/test/test_placement_planner_validity_wiring.py --tb=short: 8 passed in 0.14s. Initial unconfigured attempts lacked rclpy and then loaded an unrelated ROS pytest collection plugin; the configured focused run above resolves these environment failures.
- python3 docs/status/evidence/occ_reset_validity_20261103/review_g2/audit.py: source score_g2 pass; counts V1=210,V2=30,V3=240,ownership=60; mutations V3 9999ms, absent robot_refresh, ownership settle 9999ms all fail. Copies only; original artifacts unchanged.
- Did not repeat owner live timing or all 18 selftests. The reported 14 hull-gates environment failures are not independently reproduced here and are not counted as passed. Integration must establish working dependencies in its own rehearsal before scoring.

## Acceptance

Integration owner binds ae363955 as implementation starting point, completes exact runnable commands and full product/tool/input/library freeze per existing plan, then runs same-source rehearsal and four-operation O9 before the planned V1–V3/P/H/L/R score. Any evaluation entry/wiring changes are committed before scoring. Formal candidate and input manifest must identify all actual files, seeds and clocks; the two-frame qualification manifest alone is not a full long-workload manifest. These are the existing plan's entry requirements, not new metrics. Preserve evidence and issue real pass/fail/not_evaluated with no requirement to retry until green.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| OCC-RESET-VALIDITY-INTEG | claude/glm-5.3 | OCC-RESET-VALIDITY-IMPL gen2 | ae363955001a01b2aa8f2d670a5e5783cc5c90ec | Existing contract §§5–8 integration | Fixed gates and budgets, original evidence retained | V1–V3, P/H, L120min, R frozen sweep, O9, disk judge/replay | Clean final candidate/tool SHAs and durable evidence manifest |

## Pointers

- docs/plans/OCTOMAP_RESET_VALIDITY_NEXT_20261103.md
- docs/agents/discuss/2026-11-03_1755_octomap-reset-validity-g2.md
- docs/status/evidence/occ_reset_validity_20261103/review_g2/audit.py
- docs/status/evidence/occ_reset_validity_20261103/review_g2/RESULTS.json
