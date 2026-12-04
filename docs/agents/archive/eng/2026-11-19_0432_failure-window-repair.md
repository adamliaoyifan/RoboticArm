# 2026-11-19 -- Failure-window trigger and coverage repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: FAILURE-WINDOW-REPAIR
- base_revision: 00aa301e
- started_at: 2026-11-19T04:21:00+08:00
- completed_at: 2026-11-19T04:32:00+08:00

## Summary

Direct per-topic SQLite audit disproved broad GEN6/7 T2-completeness claims. Preserved original records, repaired snapshot timing and added a mandatory actual coverage consumer. New product samples0.

## Requirement

Implement FAILURE_WINDOW_REPAIR_20261119.md at00aa301e after GEN7 StopAck; real ROS short-cache healthy/delayed controls, exact affected offline closure and immutable product/native/profile/workload proof before new capacity generation.

## Changed

- `scripts/production/failure_window.py`: narrow trigger ownership and explicit per-topic clock/window audit.
- `simulation.py`: existing wait callback, pre/post snapshots and official final consumer.
- Behavioral tests, nearest SIMULATION contract and existing regression-closure skill. Product/observer/driver source unchanged.

## Verification

- Actual native ROS recorder short-cache healthy passes all5 topics with14.03s pre/27.04s post minimum,<=0.23s gap; delayed-only negative fails. Native source identity and raw bytes preserved.
- Final official CLI audit12/12 controls, including rejudged native bytes and historical failures.656/656 exact tests,0 fail/error/skip,153 subtests.
- Installed273 pass,2275 product-source/native/profile/workloads unchanged. No rebuild or Gazebo run. Skill quick_validate pass.

## Result

- pass in collector/control scope at8c73189b. Old T2 windows remain incomplete; GEN8 fresh mixed sequences required, no physical-full claim or frame27 completion.

## Pointers

- `docs/agents/discuss/2026-11-19_0420_failure-window-repair.md`
- `docs/status/evidence/final_qualification/20261119/window_repair/REPORT.md`
