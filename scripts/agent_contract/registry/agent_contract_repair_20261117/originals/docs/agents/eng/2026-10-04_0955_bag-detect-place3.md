# 2026-10-04 -- bag detection and three-box placement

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
