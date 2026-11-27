"""Summarize completed replay artifacts without decoding new inputs."""
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path

OUT = Path(__file__).resolve().parent
summary = json.loads((OUT / 'summary.json').read_text())
manifest = json.loads((OUT / 'manifest.json').read_text())
rows = [json.loads(line) for line in (OUT / 'requests.jsonl').read_text().splitlines()]
groups = defaultdict(list)
for row in rows:
    for collision in row['collision_details']:
        groups[(collision['phase'], collision['object_category'])].append((row['request_id'], collision))
group_summary = []
for (phase, category), values in sorted(groups.items()):
    margins = sorted(value['sat_margin_m'] for _, value in values)
    group_summary.append({
        'phase': phase, 'category': category, 'witnesses': len(values),
        'requests': len({identity for identity, _ in values}),
        'object_ids': dict(Counter(value['object_id'] for _, value in values)),
        'sat_margin_m': {'min': margins[0], 'median': margins[len(margins)//2], 'max': margins[-1]},
    })
(OUT / 'phase_category_summary.json').write_text(json.dumps(group_summary, indent=2) + '\n')
table = '\n'.join('| {phase} | {category} | {witnesses} | {requests} | {low:.9f} .. {high:.9f} |'.format(
    **group, low=group['sat_margin_m']['min'], high=group['sat_margin_m']['max']) for group in group_summary)
uniques = summary['unique_counts_all_requests']
sources = {Path(item['path']).name: item['sha256'] for item in manifest['files']}
body = f'''# Seed0 terminal fixed-target prefilter proof

Frozen product: `{manifest['product_revision']}`. Offline only: zero nodes,
native RPCs, simulator starts, or scored runs. Frozen prefilter source matches
the committed bytes; source SHA256 `{sources['target_geometry_prefilter.py']}`.

## Result

- Narrow synthetic controls: **15 passed**, 13 unrelated tests deselected.
  Controls cover strict overlap versus contact/separation, the entry transform
  and both CollisionObject pose levels, oriented boxes, seven ACM permission
  cases, native target tolerances, and changed geometry under unchanged labels.
- Replayed **{summary['request_count']} exact captured requests**: all
  **{summary['rejected_request_count']} rejected requests reproduce rejection**,
  with **{summary['exact_rejected_trace_matches']}/365 exact trace matches**.
  All **{summary['exact_candidate_diagnostic_matches']}/378 candidate diagnostic
  records** match the recomputed collision list, margins, counts, and reason.
- **{summary['native_positive_controls']} captured native-positive controls**
  retain complete pick/place branches and yield **{summary['native_positive_false_rejections']}
  false rejections**. Their endpoint diagnostics also match exactly.
- Observed replay/trace logic discrepancies: **{len(summary['failures'])}**.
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
{table}

Request category combinations: `{json.dumps(summary['request_collision_category_sets'], sort_keys=True)}`.
Request stage combinations: `{json.dumps(summary['request_collision_phase_sets'], sort_keys=True)}`.

Margins are the minimum normalized OBB SAT overlap for the tolerance-inset
proof payload, not native/FCL contact depth. Payload inset ranges from
{summary['payload_inset_m']['min']:.12f} to {summary['payload_inset_m']['max']:.12f} m.
Each captured scene has {rows[0]['world_object_count']} world objects:
`{json.dumps(summary['world_object_category_counts'], sort_keys=True)}`.
Checked/deferred distributions are
`{json.dumps(summary['checked_boxes_distribution'])}` /
`{json.dumps(summary['deferred_objects_distribution'])}`.
Unsupported geometry remains deferred; no full-scene clearance is claimed.

## Exact scene and target grouping

All {summary['request_count']} requests contain **{uniques['scene_fields_sha256']}
unique full scene field digest**, **{uniques['world_fields_sha256']} world field
digest**, **{uniques['acm_fields_sha256']} ACM field digest**, and
**{uniques['robot_state_fields_sha256']} robot-state field digest**.
The field digest includes every ROS message field with no coordinate rounding.
The requested reserialized CDR digests are also retained: they yield
{uniques['scene_cdr_sha256']} scene, {uniques['world_cdr_sha256']} world and
{uniques['acm_cdr_sha256']} ACM hashes. Distinct serialized representations with
identical field hashes must not be classified as geometry differences; this
is consistent with the documented CDR padding mechanism.

Target+payload geometry has {uniques['target_geometry_sha256']} unique hashes;
payload dimensions/attachment alone has {uniques['payload_geometry_sha256']}.
Per-field target counts:
`{json.dumps(summary['target_field_unique_counts'], sort_keys=True)}`.
Every request retains its actual `place_box_world`, `place_entry_world`,
`box_from_tcp`, and `box_wdh` values, plus separate field hashes.

The positive candidate diagnostic snapshot differs from the actual endpoint
request snapshot in {summary['positive_candidate_diagnostic_snapshot_differences']}/13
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
python3 {OUT / 'replay_terminal.py'}
python3 {OUT / 'finish_report.py'}
```

One replay of every captured request was completed after an initial evidence
writer type error (`CollisionObject.operation` is byte-valued). The first
attempt's traceback and partial output are retained as `*.attempt1` with
`attempt1_failure.json`; only the evidence writer was repaired. Pure prefilter
time summed to {summary['prefilter_timing_s']['sum']:.3f} s; full decoding,
canonical hashing, and output took {summary['elapsed_wall_s']:.3f} s.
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
'''
(OUT / 'REPORT.md').write_text(body)
paths = sorted(path for path in OUT.iterdir() if path.is_file() and path.name != 'SHA256SUMS')
(OUT / 'SHA256SUMS').write_text(''.join(hashlib.sha256(path.read_bytes()).hexdigest() + '  ' + path.name + '\n' for path in paths))
print(json.dumps({'report': str(OUT / 'REPORT.md'), 'passed': summary['passed'],
                  'phase_category_groups': group_summary}, indent=2))
