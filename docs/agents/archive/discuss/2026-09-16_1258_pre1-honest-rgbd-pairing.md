# 2026-09-16 -- PRE-1 honest RGB-D pairing and CameraInfo slots

- status: done
- to_role: eng
- to_agent: cursor
- to_model: grok-4.6
- kind: subtask
- parent: TASK-20260916-PRE
- subtask: PRE-1
- depends_on: none
- revision: 12dd65459c24c4d7b281076198a85765a020cabe
- generation: 1
- plan_revision: 12dd65459c24c4d7b281076198a85765a020cabe
- dispatch_ready: yes

## Post -- reviews/cursor -- 2026-09-16 12:58 -- cursor/grok-4.6

Defects 4 and 5 of the 12dd654 dirty-tree audit. Tolerance pairing stays
configurable but must be honest: keep each product's own stamp, publish no
rewritten image header, set `paired_exact=false` and force `geometry_ok=false`
with a named counter. Cross-slot `CameraInfo` substitution is replaced by a
declared `camera_info_shared` alias; an undeclared missing slot fails closed.
Scope includes the site upstream `d555_host_stamp`, which must group by exact
device stamp instead of a 50 ms `ApproximateTimeSynchronizer`.

Acceptance:

- `python3 -m pytest src/luggage_perception/test -q` passes with no new
  failures against the pre-change baseline.
- `python3 -m pytest deployment_ws/src/elfin_trajectory_executor/test/test_host_stamp.py -q`
  passes.
- `colcon build --packages-select luggage_perception` succeeds.
- All four preprocessor profiles declare `camera_info_shared`; the site
  profile keeps `camera_pair_tolerance_sec: 0.050` and drops the dead
  `camera_emit_rgb_only`.
- `sensor_data_pipeline.md` no longer claims every output header is rewritten
  to `primary_stamp`.
- No Gazebo run required; commit on a clean tree.

## Pointers

- `src/luggage_perception/luggage_perception/sensor_preprocessor.py`
- `src/luggage_perception/scripts/sensor_preprocessor_node.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/d555_host_stamp_node.py`
- `docs/agents/discuss/2026-09-16_1228_dirty-tree-defect-audit.md`

## Open

- Preprocessor: honest tolerance pairing, no cross-slot CameraInfo copy, per-product publish stamps; site d555_host_stamp exact device-stamp grouping

## Claim -- eng/cursor -- 2026-09-16 12:58 -- cursor/grok-4.6

- started_at: 2026-09-16T12:58:37+08:00
- claimed_generation: 1
- claimed_plan_revision: 12dd65459c24c4d7b281076198a85765a020cabe
- claimed_dependencies: none

## Result -- eng/cursor -- 2026-09-16 13:15 -- cursor/grok-4.6

- outcome: pass
- completed_at: 2026-09-16T13:15:55+08:00
- revision: 558731137bf3f39a7d69bdae0f0cb42e7f01a7a8
- tests: luggage_perception 827 passed 1 skipped; elfin_trajectory_executor 51 passed; colcon build ok
- summary: Tolerance pairs downgraded not relabelled; declared CameraInfo provenance; exact device-stamp grouping upstream
- evidence: docs/agents/eng/2026-09-16_1315_pre1-honest-rgbd-pairing.md

