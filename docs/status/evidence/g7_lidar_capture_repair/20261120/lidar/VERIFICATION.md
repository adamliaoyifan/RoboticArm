# G7 LiDAR evidence CLI verification

This is offline engineering qualification. No simulation, build, native service
call or scored case was launched. Product/geometry/margins/budgets are unchanged.
The independent unit is integrated under the root's existing G7-REPAIR claim.
Final source bytes are pinned in `source_hashes.json`; the control runner also
hashes the actual CLI, fixtures, invocation files and its own executable inputs.

Commands and direct observations:

- `scripts/production/run.sh env PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest scripts/production/test_lidar_evidence.py -q`: 22 passed in 6.18s.
- `scripts/production/run.sh python3 scripts/validation/gate_controls.py --config docs/status/evidence/g7_lidar_capture_repair/20261120/lidar/fixtures_v2/controls.json --output docs/status/evidence/g7_lidar_capture_repair/20261120/lidar/controls_final`: exit 0, 22/22 expected official CLI outcomes. Exact stdout/stderr/argv/timing and input hashes are in each result case.
- `scripts/production/run.sh python3 scripts/production/lidar_evidence.py --run docs/status/evidence/g5_startup_observation_repair/20261120/claude_eval/coverage1 --output docs/status/evidence/g7_lidar_capture_repair/20261120/lidar/g6_rejudgment_final.json`: exit 1, `not_evaluated`; no retained raw, settled or masked LiDAR and no joined integrated Livox receipt. Archived map/native metrics remain measured: one complete map, 2434 fully-free active columns, 14 native requests, 5086 world objects / 5083 voxel objects each, budget 2 seconds. Original g6 files/verdicts were not modified.

Preserved repair history:

- Initial pytest invocation without disabling ROS plugin autoload failed at
  collection on an existing unrelated `pickup_continuation_fixtures` import.
  No CLI case ran. The focused command disables autoload.
- Initial focused run had 21 passes / one failed synthetic missing-receipt
  case: the fixture's singular case name did not remove the plural receipts
  stage. Corrected that factory condition; the actual judge was unchanged.
- `fixtures/` and `controls/` preserve the failed first archived control matrix.
  Relative run paths produced relative archived geometry references in the
  fixture factory, while pytest's absolute temporary roots had hidden it.
  Normalizing factory paths with `resolve()` fixed this; `fixtures_v2/` plus
  `controls_v2/` preserve 22/22 pass. `controls_final/` repeats that matrix over
  final source, adding receipt status counts and avoiding consumption of the
  mutable parent manifest (which would create a circular input hash).
- `g6_rejudgment.json` preserves the earlier same-scope missing-data judgment;
  `g6_rejudgment_final.json` binds the final judge bytes.

Source-established mechanism: observer subscription IDs are decimal cloud
acquisition stamps (`observer_node.cpp`); `optical_points` retains one XYZ tuple
per input point, so receipt raw_points equals masked width*height; accepted
points and free/hit keys come from actual per-scan admission/integration
(`observer.cpp`). No in-domain criterion was relaxed.

Limits: qualification uses synthetic control factories, not live LiDAR facts.
The receipt schema provides no voxel-level sensor attribution. Revision/epoch
ordering establishes inclusion in a later usable observed map; server elapsed
fields cannot split queue/construction/search or establish a speed mechanism.
One joined acquisition is a finite witness, not an accuracy or reliability rate.
