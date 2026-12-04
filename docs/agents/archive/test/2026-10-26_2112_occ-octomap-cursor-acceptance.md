# 2026-10-26 -- Independent OctoMap O0-O9 and S1-S3 acceptance

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-ACCEPTANCE
- revision: 9f1547f3d79c235da99b55bd3e51f300745952bf

## Summary

Campaign on product `9f1547f3` with plan `a0121527` is complete. Overall product acceptance **fails** because O5 representative missed integrate and surface bounds on all 4 subgroups (n=30). O0-O4, O8, O9, and S1 pass. O6/O7 were not started (O5 stop rule). S2/S3 ran 9/9 episodes with 120 integrated frames and qualified maps; A-only uniqueness and S3 no-input exact logodds were not sampled. Harness commit `d3cb53ea` on `agent/test/occ-octomap-cursor-g1`. Do not close OCTOMAP-OBSERVATION or unlock OCC-BACKEND-COMPARISON.

## Commands

- `python3 scripts/g3/occ_observer_eval.py o0|fixtures|correctness|capture-overhead|benchmark --profile representative`
- `install_observer/.../observer_eval_native --gate o1|o2|o3|o4|o8|bench`
- `python3 scripts/g3/occ_observer_sensor_sim.py --cases static,moving-camera,occluded --repeat 3`
- `python3 -m pytest -q src/uld_occ_observer/test/test_eval_cli.py`: 4 passed

## Evidence

- `docs/status/evidence/occ_owner_b1/occ_octomap_cursor_g1_20261026/run01/FINAL_REPORT.md`

## Result

- fail

## Pointers

- `docs/agents/discuss/2026-10-26_1842_occ-octomap-cursor-acceptance-g1.md`
- `docs/status/evidence/occ_owner_b1/occ_octomap_cursor_g1_20261026/run01/`
- worktree `/tmp/elfin-occ-octomap-cursor-g1` harness `d3cb53ea9be7ec478425d6f23ec78433f223e2cd`
