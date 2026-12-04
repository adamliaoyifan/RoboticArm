# 2026-09-16 -- DSIM-3 generation 2 camera-cloud and stamped TF

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: D555-SIM-DEPTH-20260909
- subtask: DSIM-3
- base_revision: e15d6e16b4684abd833aa8342f27a7c22b4eee25
- started_at: 2026-09-16T23:44:38+08:00
- completed_at: 2026-09-16T23:59:20+08:00

## Summary

DSIM-3 generation 2 passed on `d37b728`. Remaining active ROS 2/eval camera-cloud consumers now join on aligned depth, and stamped TF lookups fail closed when a newer transform exists but the exact acquisition stamp does not.

## Requirement

- Close DS3-C0 through DS3-C3 on the DSIM-1/2 worktree. Simulation chain only; do not treat ROS 1 `allow_latest_tf_fallback` or `robot_self_point_filter` as in-scope unless on the sim cargo/obstacle/support path.

## Changed

- PF-R9 probes, Gate-4 eval, PF-R6 research capture, Gate-5 fixtures, `docs/CONTEXT.md`
- `src/luggage_perception/test/test_dsim3_fail_closed.py`
- `src/luggage_perception/test/test_pf_g2a_stamped_status_tf.py`

## Verification

- `python3 -m pytest -q src/luggage_perception/test/test_dsim3_fail_closed.py src/luggage_perception/test/test_pf_g2a_stamped_status_tf.py src/luggage_perception/test/eval/test_gate5_bag_readiness.py src/luggage_perception/test/eval/test_pf_a1_static_audit.py src/luggage_gazebo/test/test_sim_livox_bridge.py`: 57 passed.
- C3 30 s graph: PointCloud2 topics are Livox plus semantic cargo/obstacle only; one `/clock` publisher.

## Result

- pass at `d37b7286879e551ec4265b20ce9857a00abceb1e`.

## Pointers

- `docs/agents/discuss/2026-09-16_2328_d555-sim-dsim3-g2-cloud-tf-closure.md`
- `docs/status/evidence/d555_sim_depth/dsim3_20260916_2348/`
- worktree: `/home/adamliao/work/elfin_humble_ws_dsim1`
