# R2 generation3 frontier evidence

`manifest.json`: module-scope pass. Plan/base `9fd6fa0b`; implementation `93e0fe8b`,
follow-up cross-window pair state `475d8377`. No build/install/native/simulation.
Unrelated shared worktree changes are preserved and recorded separately.

`FrontierCursor.advance` limits both admission and producer work per resumable
quantum. Heap merging descending X axes reproduces the original raw ordered
sequence. Only a tied X row is materialized to resolve the existing hash tie order.
Pending counts cover ungenerated candidates after coordinate discovery and remain
unknown before that; exhaustion is explicit. Original `bound_frontier` is the
single-prefix compatibility wrapper. `pair_boundary_groups` optionally accepts a
caller-owned `seen_poses` set for one exact geometry/request; the old flattened
wrapper retains its default behavior. A paired old interior already tried in a
previous window cannot prevent selection of the next eligible old interior.

69 tests pass: full eager/reference ordered identity equality for bounded varied
origins/heights/headings; >128 actual occupied deep refusals followed by a real
admitted next-deep continuous pose; pause within a row and after selection before
admission; map/geometry/policy binding refusal; structural17-work-event limit
without full Cartesian construction; pair identity, cross-window continuation;
prior20 frontier controls plus selected-pose admission/diagnostics.

```bash
PYTHONPATH=src/luggage_planning:src/luggage_packing:src/luggage_description:src/luggage_perception:src/luggage_common python3 -m pytest -q src/luggage_planning/test/test_frontier_cursor.py src/luggage_planning/test/test_placement_frontier.py src/luggage_packing/test/test_selected_pose_admission.py src/luggage_packing/test/test_selected_pose_diagnostics.py
```

`attempt01/runner.py` reconstructs profile03's exact captured map, actual frozen
attachment and old registered floor pool from G1 original3 third request. It
checks content hashes and the saved original decisions. Three alternating
reference/changed fixed128 runs reproduce all128 candidate IDs/reasons/decisions
exactly. All128 are refused; no accepted target is fabricated. Transform
constructions51238→129; median reference .547027 s / changed .203283 s,
ratio .371613. Timed admission capture is disabled equally in both arms; native
and scene-binding are not invoked. This demonstrates fixed-work component
reduction, not a whole-request or live-capacity improvement. Source SHA identifies
exact commit93e0fe8b; the later commit changes only optional pair-window state,
not the measured cursor/prefix implementation.

The runner preserves its source, G1 reference source, input references/hashes,
six complete decision lists and summary. It is invoked using the ROS environment
for decoding archived CDRs, while loading the changed Python module from source:

```bash
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/packing_search_optimization/20261119/repair_g2/frontier/attempt01/runner.py --case docs/status/evidence/packing_search_optimization/20261119/O6/claude_eval/original3 --output <fresh-prepared-output-directory>
```

Copy `reference_frontier.py` and runner to a fresh output directory before replay;
keep previous evidence immutable. No rerun is needed for this module closure.
Root owns integration of shared128 ranking windows, R3 contact opportunities and
final whole-chain verification. Module batches rank only their accepted subset;
root must retain shared pending windows to preserve the old128 compactness order.
