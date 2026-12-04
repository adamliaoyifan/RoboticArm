# 2026-09-29 -- ST02 shared v2 ROS boundary substrate

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: FRAME-MIGRATION-20260929
- subtask: ST02
- base_revision: 4da9b68047b2fbc2175c11743bf5cd18f62b1fc8
- started_at: 2026-09-29T17:39:36+08:00
- completed_at: 2026-09-29T18:01:52.848765+08:00

## Summary

Implemented six strict v2 message types, service binding, ROS-free contracts and
diagnostics, explicit planning/perception adapters and full transform tests.
Fixed a measured rosidl NumPy-scalar decoding mismatch without weakening plain
contracts. Clean final build and all 134 cases pass. No live endpoint enabled.

## Requirement

ST02 generation 2 plan 1e01694: preserve v1, execute 64 serialization matrix
positives and all applicable negatives with independent mutation oracles, keep
frame/request/scene/map identities and orientation, and diagnose before effects.

## Changed

- `src/luggage_msgs/msg/*V2.msg` and `srv/ValidatePoseV2.srv`; CMake registration.
- `src/luggage_description/luggage_description/frame_diagnostics.py`, `frame_sequence_contracts.py`, `frame_transforms.py`, `ros_frame_bindings/`; explicit msgs dependency.
- Planning/perception `frame_message_adapters.py` boundary modules.
- `src/luggage_planning/test/test_frame_migration_messages.py`.
- `docs/architecture/frame_contracts.md`.

## Verification

All commands use the isolated worktree, sourced Humble and final install/verified:

- `colcon --log-base log/verified build --build-base build/verified --install-base install/verified --symlink-install --packages-up-to luggage_description luggage_msgs luggage_perception luggage_packing luggage_planning luggage_gazebo`: exit 0, 10 packages.
- `python3 -m unittest discover -s src/luggage_planning/test -p test_frame_migration_messages.py -v`: 8 methods, 134 cases (64 positive/63 rejection/7 additional); zero unexpected accepts or identity loss, both mutants detected.
- `python3 -m unittest discover -s src/luggage_description/test -p test_frame_contracts.py -v`: 15/15.
- `python3 scripts/check_frame_contracts.py --mode baseline --output /home/adamliao/work/elfin_humble_ws/docs/status/evidence/frame_migration/ST02-20260929/attempt-2/baseline`: exit 0, 50/50.
- `python3 scripts/check_frame_contracts.py --mode migration --output /home/adamliao/work/elfin_humble_ws/docs/status/evidence/frame_migration/ST02-20260929/attempt-2/migration`: expected exit 2, 24 pending.
- 13 installed module origins verified; 40 v1 type files unchanged; clean checkout.
- First failed attempt and repair analysis retained, no sim/hardware launched.

## Result

Pass at `304d48c383f30e95b39b0426502b535e843198ca` on integration/frame-migration-st02-20260929.
This certifies shared offline serialization, not producer/consumer migration.

## Pointers

- `docs/agents/discuss/2026-09-29_1739_frame-stage-02-g2.md`
- `docs/status/evidence/frame_migration/ST02-20260929/summary.md`
- `docs/status/evidence/frame_migration/ST02-20260929/manifest.json`
- `docs/status/evidence/frame_migration/ST02-20260929/attempt-2/cases.jsonl`
- `304d48c383f30e95b39b0426502b535e843198ca`
