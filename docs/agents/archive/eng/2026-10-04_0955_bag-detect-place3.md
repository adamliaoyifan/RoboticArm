# 2026-10-04 -- bag detection and three-box placement

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- completed_at: n/a
- started_at: unknown
- base_revision: unknown
- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-I

## Summary

The floor-pick rosbag detects the suitcase. Placement of the three
catalog boxes on the deploy container succeeds without YOLO or a
point cloud.

## Evidence

Bag `~/work/robotarm_bags/20260916_212503_floor_box_pick/bags/pick`
(mcap; Humble `ros2 bag play` rejects the Jazzy metadata). Read
directly: 86/111 segmenter frames accepted cargo. Prompt
`luggage on a platform viewed from directly above` at about 0.89.
Three `detection/latest` records are `success=true`, `height_valid=true`.
First pose `(-0.082, 1.248, 0.108)`, size about `0.63 x 0.29 x 0.26`,
5743 cargo points.

Placement used `solve_placement` on `scene_tf_deploy.yaml` for
carryon, standard, carryon. All three received floor slots. Atlas
files are still bound to scene hash `fb0dfdc1`; the live scene hash
is `35f15c4c` because the pickup platform height changed. The atlas
loaded under warn and did not reject the slots (`atlas_status=unknown`).

Result: `docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_place3_no_perception_20261004/result.json`
in the ST09 worktree. No Gazebo arm motion was run.

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-04_0955_bag-detect-place3.md`

## Requirement

Exact original requirement not recovered; not_evaluated. Original task/context excerpt follows; no requirement is reconstructed from an outcome.

> The floor-pick rosbag detects the suitcase. Placement of the three
> catalog boxes on the deploy container succeeds without YOLO or a
> point cloud.

## Result

Original note excerpt; retained as a historical claim, not a new task verdict.

> The floor-pick rosbag detects the suitcase. Placement of the three
> catalog boxes on the deploy container succeeds without YOLO or a
> point cloud.

## Historical provenance

Imported from `docs/agents/eng/2026-10-04_0955_bag-detect-place3.md`; original SHA-256 `c1a9418bcdfc92ae107e26bab4df168ae0e191e10f07576d2c2e338514c208af`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `base_revision`: unknown. Original field absent; compatible task thread is missing, ambiguous or lacks a unique matching lifecycle event. Git/file times and filename HHMM do not establish lifecycle time/revision.
- `started_at`: unknown. Original field absent; compatible task thread is missing, ambiguous or lacks a unique matching lifecycle event. Git/file times and filename HHMM do not establish lifecycle time/revision.
