# 2026-10-04 -- ST09-I reachability scene hash

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Place-atlas identity is now the arm-to-container fingerprint, not the
MD5 of the whole scene file. Pickup-platform edits no longer refuse the
sim atlas. Placement returns reachable slots ahead of unknown deep
slots, and the motion driver asks for the full feasible list when the
atlas cannot rank. Run13 loaded the atlas and saw 267 reachable slots.
The route then stopped at `PLANNING_BUDGET_EXHAUSTED`. G3 was not started.

The mailbox row `Q-20261004-2` is addressed to `cursor/opus5`. This
session is `cursor/grok-4.7` and did not claim that row.

## Changed

- `src/luggage_planning/luggage_planning/atlas_runtime.py`
- `src/luggage_planning/luggage_planning/deploy_profile.py`
- `src/luggage_planning/scripts/trajectory_selector_node.py`
- `src/luggage_planning/scripts/motion_planner_node.py`
- `src/luggage_planning/scripts/reachability_atlas_builder.py`
- `src/luggage_planning/data/reachability_atlas_deploy_sim/*.yaml`
- `src/luggage_packing/luggage_packing/placement_solver.py`
- `src/luggage_packing/scripts/placement_planner_node.py`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py`
- `src/luggage_planning/test/test_atlas_runtime.py`
- `src/luggage_packing/test/test_placement_solver.py`

Worktree `/tmp/elfin-st09-converge-i`, on top of `99d8828`. Not committed.

## Verification

- `pytest test_atlas_runtime.py` reachability-hash, hash-policy, and strict-hash tests, plus `TestRankedFeasibleCandidates`: passed. Two pre-existing deploy-cell hash equalities still fail (`98313fb8` vs `35f15c4c`); those files were not edited.
- Offline `load_runtime_atlas` on `atlas_runtime_deploy_sim.yaml` with the live deploy scene: `loaded=True`, message `scene_tf file hash differs (diagnostic, atlas=fb0dfdc1, current=35f15c4c)`.
- G2 run13 `--n 1 --sequence carryon`: vacuum attach succeeded; placement `returned=768/768 bands=reachable:267,unknown:501 depth=0.200..1.300`; selector `atlas load: ok`, `seeded=309 dropped=55`; fail `PLANNING_BUDGET_EXHAUSTED`. Stack stopped.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run13_20261004/`
- `docs/agents/discuss/2026-10-04_1318_st09-i-g2-autoloop-run10.md`
