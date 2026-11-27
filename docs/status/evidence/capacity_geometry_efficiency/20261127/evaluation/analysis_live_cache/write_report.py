"""Render the response-only live cache analysis from its preserved outputs."""
from pathlib import Path
import hashlib
import json

OUT = Path(__file__).resolve().parent
summary = json.loads((OUT/'summary.json').read_text())
manifest = json.loads((OUT/'input_manifest.json').read_text())
for name, value in manifest['outputs'].items():
    assert hashlib.sha256((OUT/name).read_bytes()).hexdigest() == value
data = summary['consumers']
atlas, aperture = data['atlas_ik'], data['aperture_ik']
count = atlas['responses'] + aperture['responses']
hits = atlas['cache']['hits'] + aperture['cache']['hits']
preparation = sum(row['cache']['preparation_s']['total_s'] for row in (atlas, aperture))
native_elapsed = sum(row['elapsed_s']['total_s'] for row in (atlas, aperture))
table = ['| Consumer | Requests / recorded responses | Cache hit / miss | Scene build sum (s) | Native response elapsed sum (s) |',
         '|---|---:|---:|---:|---:|']
for name, row in data.items():
    cache = row['cache']
    hit_miss = f"{cache['hits']} / {cache['misses']}" if cache['diagnostic_rows'] else 'not exposed'
    build = f"{row['stages']['scene_build']['total_s']:.6f}" if 'scene_build' in row['stages'] else 'not exposed'
    table.append(f"| {name} | {row['requests']} / {row['responses']} | {hit_miss} | {build} | {row['elapsed_s']['total_s']:.6f} |")
missing = aperture['requests_without_response'][0]
root = next(row for row in summary['root_and_consumer_timing'] if row['name'] == 'whole_preparation')
text = f'''# coverage1 live native scene-cache diagnostics

The completed **FULL_CYCLE_PASS** case demonstrably exercised the O4 cache:
**{hits:,}/{count:,} recorded IK responses ({100*hits/count:.3f}%)** report a hit.
All hits report zero scene decode and scene build time. The retained scene count
never exceeds one. This is evidence of live cache use, not an old/new live
speedup experiment or an end-to-end reliability estimate.

## Provenance and scope

Case: `evaluation/coverage1`; installed product revision
`{summary['product_revision']}`. The case build receipt's four native runtime
digests agree with the offline-tested `product_source_identity.json` and the
isolated source bytes. The recorded runtime package share points to the current
`/tmp/elfin-capacity-geometry-20261127/install-production` prefix. The installed
`luggage_planning/lib/luggage_planning/grasp_local_check_node` hash is
`{summary['installed_binary_sha256']}`, matching both install02 and the frozen
dispatch bundle. Every decoded request/response model identity equals the
recorded runtime URDF+SRDF hash `{summary['model_sha256']}`.

Together with the response-only O4 cache diagnostics and the service wiring,
these bind the observed behavior to the tested implementation and current
installation. This analysis does not add a process-memory or `/proc/PID/exe`
capture. It verifies the preserved launch/install/source evidence and actual
responses without executing any backend.

Only the completed preparation boundary index, selected CDR request/response/
terminal files, preparation trace, small launch/build/manifests, and focused
installed source/message files were read. No runtime metrics stream was read;
no ROS node, service request, native replay or simulator was started.
`input_manifest.json` records **{len(manifest['inputs']):,}** read inputs and their
SHA256/size; stored gzip and raw CDR SHA256 and lengths are checked individually.
`rows.jsonl` preserves all {sum(row['responses'] for row in data.values()):,}
decoded response rows, full diagnostics, raw identities and paired request
budgets. `summary.json` retains per-consumer distributions and field presence.

## Recorded consumers

{chr(10).join(table)}

Atlas and aperture call the same persistent SnapshotToolIK service. The Atlas
responses report **19** misses, each with positive scene build time, and **19**
distinct scene hashes. All **1,726** recorded aperture responses are hits,
covering **15** scene hashes. Thus cache reuse crosses the named caller boundary;
these are not separate per-consumer caches. The reported retained wire size is
at most **776,329 bytes**; it is not a native-memory bound or RSS measurement.

Total native IK elapsed is **{native_elapsed:.6f}s**. Total scene preparation
(lookup/eviction + decode + build) is **{preparation:.6f}s**, including
**{atlas['stages']['scene_build']['total_s']:.6f}s** building and
**{atlas['stages']['scene_decode']['total_s']:.6f}s** decoding. The first Atlas
response has **0.366301042s** scene build, **0.367458022s** elapsed and
`DEADLINE_OR_CHECK_CAP`; it is incomplete/unsuccessful and exceeds its request
budget. Remaining Atlas outcomes are 50 `EXACT_TARGET_CHECKED`. Aperture
outcomes are 943 `EXACT_TARGET_CHECKED` and 783 `NO_VALID_IK`. Failures and
unselected proposals remain in all totals.

One aperture request (`{missing['request']['file']}`) has no response record.
Its budget is **{missing['request']['budget_s']:.9f}s** and its preserved
`{missing['terminals'][0]['file']}` terminal says `CANCELLED_OR_DEADLINE`,
`response_received=false`. No elapsed time, hit/miss status or solver result is
imputed for it. The 100% aperture hit statement applies to recorded responses.

Local and connection response schemas do **not** expose `scene_cache`,
`scene_decode` or `scene_build`. Their source paths still construct their own
private scenes; O4 modifies the exact-target SnapshotToolIK path only.
Local `initialization_s` totals **{data['local']['stages']['initialization_s']['total_s']:.6f}s**;
connection `initialization_s` totals
**{data['connection']['stages']['initialization_s']['total_s']:.6f}s**. Neither is
relabeled as scene-build time. Local `ik_inclusive_s` and `collision_s` overlap;
connection `pipeline_reported_s` lies within `pipeline_s`. These fields must not
be added as exclusive phases. Connection `pipeline_s` totals
**{data['connection']['stages']['pipeline_s']['total_s']:.6f}s**; its 192 responses
contain 120 checked connections and 72 incomplete `DEADLINE` outcomes. All 72
deadline responses exceed their own request budget and are preserved as such.
These are separate connection diagnostics, not evidence of an O4 cache miss.

The boundary index additionally contains 8 connection-check and 13 certification
responses. They are different validation services and are outside the four
consumer response groups above; no cache measurement is inferred for them.

## Timing interpretation

The root trace records `whole_preparation` **{root['total_s']:.6f}s**; the final
Prepare response reports **{summary['prepare_response']['elapsed_s']:.6f}s**.
The trace's carry-connection intervals total **511.774893s**, while the separate
connection service elapsed sum is **451.590854s**. These are different, partly
nested intervals, not an additive decomposition of whole preparation.
Native response elapsed excludes transport/consumer overhead. Paired boundary
intervals are recorded separately and include collection, request/response
transport and waiting; they are not substituted for native timer values.

Connection planning is the largest measured service-time contributor in this
case. The offline 97.045% scene-preparation reduction does not quantify a live
end-to-end improvement: this case has no matched old implementation run, and
these diagnostics do not hold live workload/order/state constant across versions.
There is one completed box, so no campaign capacity or population reliability
claim follows from this analysis.

## Reproduce and preserved extraction failure

Run `analyze.py` through the current production `run.sh` with `/usr/bin/nice -n 19
/usr/bin/python3`; the exact argv is in `input_manifest.json`. Run in a fresh
analysis directory with the same relative case/base layout; the script refuses
to overwrite `summary.json`. `write_report.py` renders this document from the
hash-bound outputs.

The first extractor assumed request IDs were globally unique per consumer.
The archive repeats two connection IDs 16 and 2 times. Original code/log and
`attempt1_manifest.json` are preserved. The corrected extractor joins ordered
request occurrences to responses, verifies snapshot/model/scene identities and
keeps the occurrence number. No raw archive or product file was modified, and
the failed extraction did not rerun a live or native workload.
'''
(OUT/'REPORT.md').write_text(text)
print('wrote REPORT.md')
