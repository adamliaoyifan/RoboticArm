# Seed0 terminal fixed-target prefilter proof

Frozen product: `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`. Offline only: zero nodes,
native RPCs, simulator starts, or scored runs. Frozen prefilter source matches
the committed bytes; source SHA256 `86d3409e0f56cde9fbc75a7f278b82334025820043acfa458ad8a0fa154e6f09`.

## Result

- Narrow synthetic controls: **15 passed**, 13 unrelated tests deselected.
  Controls cover strict overlap versus contact/separation, the entry transform
  and both CollisionObject pose levels, oriented boxes, seven ACM permission
  cases, native target tolerances, and changed geometry under unchanged labels.
- Replayed **378 exact captured requests**: all
  **365 rejected requests reproduce rejection**,
  with **365/365 exact trace matches**.
  All **378/378 candidate diagnostic
  records** match the recomputed collision list, margins, counts, and reason.
- **13 captured native-positive controls**
  retain complete pick/place branches and yield **0
  false rejections**. Their endpoint diagnostics also match exactly.
- Observed replay/trace logic discrepancies: **0**.
  This establishes consistency on this finite terminal workload and the named
  controls; it does not establish absence of every possible algorithm defect.

## Collision identity and stage

The `own_placed_box` label means the request's world object ID begins with
`joint-operation-placed:`; `observed_occ_voxel` means
`placement-prior-occ-voxel-`. These are identities inside each submitted scene,
not inferred truth labels. The exact object ID, canonical object SHA, frame,
outer/primitive poses, dimensions and ACM decision are preserved in
`requests.jsonl` and `witness_objects.json`.

| Stage | Object class | Witnesses | Distinct requests | SAT margin range (m) |
|---|---|---:|---:|---|
| place_release | own_placed_box | 365 | 365 | 0.013567628 .. 0.013808098 |

Request category combinations: `{"own_placed_box": 365}`.
Request stage combinations: `{"place_release": 365}`.

Margins are the minimum normalized OBB SAT overlap for the tolerance-inset
proof payload, not native/FCL contact depth. Payload inset ranges from
0.000873163311 to 0.000881241263 m.
Each captured scene has 1734 world objects:
`{"observed_occ_voxel": 1728, "other_world_object": 3, "own_placed_box": 3}`.
Checked/deferred distributions are
`{"1733": 378}` /
`{"1": 378}`.
Unsupported geometry remains deferred; no full-scene clearance is claimed.

## Exact scene and target grouping

All 378 requests contain **1
unique full scene field digest**, **1 world field
digest**, **1 ACM field digest**, and
**1 robot-state field digest**.
The field digest includes every ROS message field with no coordinate rounding.
The requested reserialized CDR digests are also retained: they yield
351 scene, 327 world and
1 ACM hashes. Distinct serialized representations with
identical field hashes must not be classified as geometry differences; this
is consistent with the documented CDR padding mechanism.

Target+payload geometry has 378 unique hashes;
payload dimensions/attachment alone has 8.
Per-field target counts:
`{"box_from_tcp": 8, "box_wdh": 7, "place_box_world": 378, "place_entry_world": 378}`.
Every request retains its actual `place_box_world`, `place_entry_world`,
`box_from_tcp`, and `box_wdh` values, plus separate field hashes.

The positive candidate diagnostic snapshot differs from the actual endpoint
request snapshot in 9/13
cases. These controls therefore use the separately captured `local_prefilter`
receipt to bind the exact request SHA and full endpoint identity. Their
candidate diagnostic verdicts also match. No candidate snapshot label is used
to authorize a reused result.

## Reproduction and evidence binding

`manifest.json` binds the capture/window/trace, every consumed compressed/raw
boundary, frozen source, controls and replay output. `SHA256SUMS` additionally
binds this report and the post-processing script. The original runtime input
files stay at the exact paths listed in the manifest; they are not regenerated.

```bash
source /opt/ros/humble/setup.bash
source /tmp/elfin-capacity-geometry-20261127/install-production/local_setup.bash
export PYTHONPATH=/tmp/elfin-capacity-geometry-20261127/src/luggage_planning:/tmp/elfin-capacity-geometry-20261127/src/luggage_description:/tmp/elfin-capacity-geometry-20261127/src/luggage_packing:$PYTHONPATH
export PYTHONDONTWRITEBYTECODE=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 -m pytest -q -p no:cacheprovider /tmp/elfin-capacity-geometry-20261127/src/luggage_planning/test/test_joint_operation_target_geometry_prefilter.py -k 'strict_overlap or entry_uses or oriented_boxes or acm_permissions or native_tolerance or same_labels'
python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/prefilter_proof/replay_terminal.py
python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed0_terminal/prefilter_proof/finish_report.py
```

One replay of every captured request was completed after an initial evidence
writer type error (`CollisionObject.operation` is byte-valued). The first
attempt's traceback and partial output are retained as `*.attempt1` with
`attempt1_failure.json`; only the evidence writer was repaired. Pure prefilter
time summed to 24.647 s; full decoding,
canonical hashing, and output took 291.782 s.
These instrumentation timings are not clean native performance measurements.

## Scope and limitations

These proofs apply only to the actual submitted fixed release/entry targets.
They do not prove the continuous placement space infeasible, capacity exhausted,
or an alternative placement policy unsuccessful. The 13 native positives are
local-branch controls, not complete-operation or carry-success certificates.

During initial preparation, a broad read of the already captured
`runtime_launch.json` header inadvertently included `sequence_ids`. That
metadata was not used for selection, computation, online feedback, or replay.
All replay inputs were thereafter restricted to this terminal request window;
no future box sequence or catalog is consumed by either script.
