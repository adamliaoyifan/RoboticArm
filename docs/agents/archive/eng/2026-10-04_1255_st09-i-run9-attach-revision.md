# 2026-10-04 -- ST09-I run9 attach revision

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Run8 `VACUUM_ATTACH` / `CALIBRATION_REVISION_MISMATCH` was a stale scene
bind, not a contract bug. The driver stamped the detection with the
launch-measured identity of `scene_tf_deploy.yaml` (`35f15c4c…`). The
vacuum node stamped the tool from `resolve_scene_tf_config_path(None)`,
which is `scene_tf.yaml.example` (`b40c85ae…`, the revision stored on the
older atlas). Attach now binds the tool and the request context to the
frame-runtime identity. The box/tool equality check is unchanged.

G2 run9 attached. The next stop is `SelectPlacePath` `ATTACHMENT_MISSING`.
G3 was not started.

## Changed

- `src/luggage_planning/luggage_planning/attachment_frame_adapters.py`
- `src/luggage_planning/scripts/vacuum_controller_node.py`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py`
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
- `src/luggage_planning/test/test_attachment_revision_propagation.py`

Worktree: `/tmp/elfin-st09-converge-i`, branch `integration/st09-converge-i-prep`.
Installed into `install-st09` before the sim run.

## Verification

- `pytest src/luggage_planning/test/test_attachment_revision_propagation.py src/luggage_planning/test/test_st09_release.py`: 19 passed.
- `pytest src/luggage_planning/test/test_frame_migration_execution.py src/luggage_planning/test/test_st09_typed_build.py`: 18 passed.
- `pytest tests/st09_parallel/I/test_mock_whole_chain.py tests/st09_parallel/I/test_carry_fault_live.py`: 6 passed.
- G2 run9: attach message `attached measured pickup_box_0001_carryon`; fail code `ATTACHMENT_MISSING`. Stack torn down by `s5_m3_run.sh`.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run9_20261004/trials.jsonl`
- `docs/agents/eng/2026-10-04_1230_st09-i-run8-vacuum-attach-plan.md`
