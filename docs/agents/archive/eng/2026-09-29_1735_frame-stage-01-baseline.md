# 2026-09-29 -- ST01 isolated source baseline

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: FRAME-MIGRATION-20260929
- subtask: ST01
- base_revision: c8ce801676db52c9f15925876253ce8b0846c68d
- started_at: 2026-09-29T17:26:39+08:00
- completed_at: 2026-09-29T17:35:08.812886+08:00

## Summary

Committed a labelled WIP snapshot on integration/frame-migration-st01-20260929;
clean Humble build and import closure passed without algorithm changes.

## Requirement

Generation 2, plan 7725d7f: exact 90-file source scope, tracked interface sources,
clean isolated checkout, required CPU/Humble dependency origins and ST00 50/15/24
regression. No live migration, simulation, hardware, or merge to master.

## Changed

- 90 paths pinned by `docs/status/evidence/frame_migration/ST01-20260929/source-snapshot.json`.
- Branch worktree: `/tmp/elfin-frame-migration-st01`.
- Primary workspace feature sources left unchanged.

## Verification

From the isolated checkout with only Humble and its fresh local install sourced:

- `colcon build --symlink-install --packages-up-to luggage_description luggage_msgs luggage_perception luggage_packing luggage_planning luggage_gazebo`: exit 0, 10 packages built, 66 seconds.
- `python3 scripts/check_frame_contracts.py --mode baseline --output /home/adamliao/work/elfin_humble_ws/docs/status/evidence/frame_migration/ST01-20260929/baseline`: exit 0, 50/50.
- `python3 scripts/check_frame_contracts.py --mode migration --output /home/adamliao/work/elfin_humble_ws/docs/status/evidence/frame_migration/ST01-20260929/migration`: expected exit 2, 24 pending.
- `python3 -m unittest discover -s src/luggage_description/test -p test_frame_contracts.py -v`: 15/15.
- `python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/frame_migration/ST01-20260929/smoke_imports.py`: 211 checks pass, zero primary-source leakage.
- Dependency audit/classification scripts in the same evidence directory: 168 package edges, 147 import roots, all origins/profile exclusions recorded.
- Source verification: 79 inventory paths tracked; 84 ST00 hashes unchanged; no dirty files before/after.

## Result

Pass at `4da9b68047b2fbc2175c11743bf5cd18f62b1fc8`. Optional learned-model
weights and standalone viewer dependency are absent; this certifies the specified
CPU build/import profile, not full deployment rosdep closure or runtime behavior.
Two corrected audit-harness reports are retained; product source required no repair.
ST02 remains queued for a separate release.

## Pointers

- `docs/agents/discuss/2026-09-29_1726_frame-stage-01-g2.md`
- `docs/status/evidence/frame_migration/ST01-20260929/summary.md`
- `docs/status/evidence/frame_migration/ST01-20260929/manifest.json`
- `4da9b68047b2fbc2175c11743bf5cd18f62b1fc8`
