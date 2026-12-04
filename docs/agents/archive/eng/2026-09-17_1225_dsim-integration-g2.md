# 2026-09-17 -- DSIM-INTEGRATION generation 2

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: D555-SIM-DEPTH-20260909
- subtask: DSIM-INTEGRATION
- base_revision: d37b7286879e551ec4265b20ce9857a00abceb1e
- started_at: 2026-09-17T11:19:13+08:00
- completed_at: 2026-09-17T12:25:46+08:00

## Summary

Closed DSIM-INTEGRATION generation 2 on satellite `e4fe7c7`. The sim RGB-D path holds 15 Hz exact-stamp joins, independent Livox at 360×32 / 10 Hz, three consecutive Gate-4 short-six runs without `--c1-g6`, and a three-pose 16UC1 plus stamped-TF oracle. Standard catalog visual is loafbrr because vintage medium is YOLO-blind at 640×360.

## Requirement

- Execute DSI-C0 through DSI-C4 on one clean revision at plan `d7b0f93`. Certify simulated colour-aligned 16UC1 RGB-D and suitcase geometry only. Do not recertify hardware, HE-2, PF-R10, PF-R7, or pick-path.

## Changed

- `src/luggage_description/luggage_description/suitcase_visual.py`
- `src/luggage_description/config/box_catalog.yaml.example`
- `src/luggage_description/test/test_suitcase_visual.py`
- `src/luggage_gazebo/scripts/pickup_box_spawner_node.py`
- `src/luggage_perception/luggage_perception/eval/dsim_c1_scoring.py`
- `src/luggage_perception/luggage_perception/eval/dsim_livox_metrics.py`
- `scripts/dsim_integration_c1_window.py`
- `scripts/dsim_livox_monitor.py`

## Verification

- `python3 -m pytest src/luggage_description/test -q`: 167 passed.
- `python3 -m pytest src/luggage_gazebo/test -q`: 118 passed, 3 skipped.
- `python3 -m pytest src/luggage_perception/test -q`: 856 passed, 4 skipped.
- `colcon test --packages-select luggage_description luggage_gazebo luggage_perception`: 1190 tests, 0 failures.
- `git diff --check`: pass.
- `scripts/check_agent_contract.sh` from primary: pass.
- DSI-C1 120 s join: colour 14.975 Hz, identity 1.0, detector 0.978, no camera clouds, one `/clock`.
- Gate-4 `gate4_run7/8/9`: all pass, `c1_g6=false`, residual 0.
- Three-pose oracle: 3/3 ok, 16UC1, TF at stamp, XY/top/support inside GATE4 limits.

## Result

- pass at `e4fe7c702f459ef5ac331b615db8b4ca2c1aaaa2`.

## Pointers

- `docs/agents/discuss/2026-09-09_1522_d555-sim-integration.md`
- `docs/status/evidence/d555_sim_depth/integration_20260917_1136/RESULT.md`
- worktree: `/home/adamliao/work/elfin_humble_ws_dsim1`
