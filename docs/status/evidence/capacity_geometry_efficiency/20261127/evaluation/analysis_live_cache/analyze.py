"""Read completed coverage1 boundary CDRs; never initializes ROS or invokes a service."""
from collections import Counter, defaultdict, deque
from pathlib import Path
import datetime
import gzip
import hashlib
import inspect
import json
import math
import statistics

from rclpy.serialization import deserialize_message
from luggage_msgs.srv import (
    CheckGraspLocalPaths, PlanSnapshotJointPathV2,
    PrepareJointOperationV2, RefineSnapshotToolTargetV2,
)

OUT = Path(__file__).resolve().parent
BASE = OUT.parent.parent
CASE = OUT.parent / 'coverage1'
BOUNDARIES = CASE / 'runtime/prepare'
WORK = Path('/tmp/elfin-capacity-geometry-20261127')
SERVICES = {'atlas_ik': RefineSnapshotToolTargetV2,
            'aperture_ik': RefineSnapshotToolTargetV2,
            'local': CheckGraspLocalPaths,
            'connection': PlanSnapshotJointPathV2}
inputs = {}


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def read(path):
    path = Path(path).resolve()
    raw = path.read_bytes()
    inputs[str(path)] = dict(sha256=digest(raw), bytes=len(raw))
    return raw


def load(path):
    return json.loads(read(path))


def raw_boundary(entry):
    stored = read(BOUNDARIES / entry['file'])
    assert digest(stored) == entry['stored_sha256']
    assert len(stored) == entry['stored_bytes']
    raw = gzip.decompress(stored)
    assert digest(raw) == entry['sha256'] and len(raw) == entry['bytes']
    return raw


def stats(values):
    values = sorted(values)
    if not values:
        return dict(count=0, total_s=None, median_s=None, p95_s=None, maximum_s=None)
    assert all(math.isfinite(v) and v >= 0 for v in values)
    return dict(count=len(values), total_s=sum(values), median_s=statistics.median(values),
                p95_s=values[min(len(values)-1, int(.95*len(values)))], maximum_s=values[-1])


assert not (OUT / 'summary.json').exists(), 'Use a fresh output directory for another analysis.'
case = load(CASE / 'manifest.json')
driver = load(CASE / 'driver/manifest.json')
assert case['capture_complete'] and driver['capture_complete']
assert case['outcome'] == driver['outcome'] == 'FULL_CYCLE_PASS'
launch = load(CASE / 'runtime/launch.json')
model = digest(read(CASE / 'runtime/robot.urdf') + read(CASE / 'runtime/robot.srdf'))
assert model == launch['model_sha256']
build = load(CASE / 'build_receipt.json')
product = load(BASE / 'scene_cache/product_source_identity.json')
install = load(BASE / 'engineering/install02.json')
bundle = load(BASE / 'contract/dispatch_bundle.json')
assert case['revision'] == build['revision'] == bundle['product_revision']
assert bundle['workspace'] == str(WORK)
assert all(build['source_after'][name] == value for name, value in product['files'].items())
for name, value in product['files'].items():
    assert digest(read(WORK / name)) == value
binary = WORK / 'install-production/luggage_planning/lib/luggage_planning/grasp_local_check_node'
binary_sha = digest(read(binary))
assert bundle['protected_files'][str(binary)] == binary_sha
installed = next(row for row in install['checks'] if row.get('name') == 'luggage_planning/grasp_local_check_node')
assert installed['passed'] and installed['path'] == str(binary) and installed['sha256'] == binary_sha
assert launch['package_shares']['luggage_planning'] == str(WORK / 'install-production/luggage_planning/share/luggage_planning')
source_contracts = [
    'src/luggage_planning/src/snapshot_joint_path_node.cpp',
    'src/luggage_planning/luggage_planning/joint_operation/prepare_node.py',
    'src/luggage_planning/luggage_planning/joint_operation/ik.py',
    'src/luggage_planning/luggage_planning/joint_operation/connection.py',
]
for name in source_contracts:
    read(WORK / name)
for service in SERVICES.values():
    module_path = Path(inspect.getfile(service.Response)).resolve()
    assert module_path.is_relative_to(WORK / 'install-production')
    read(module_path)

index_raw = read(BOUNDARIES / 'boundaries.jsonl')
index = [json.loads(line) for line in index_raw.splitlines()]
boundary_counts = Counter(entry['boundary'] for entry in index)
requests = {name: [] for name in SERVICES}
pending = {name: defaultdict(deque) for name in SERVICES}
occurrences = {name: Counter() for name in SERVICES}
responses = []
terminals = defaultdict(list)
prepare = None
for entry in index:
    boundary = entry['boundary']
    if boundary == 'prepare_response':
        msg = deserialize_message(raw_boundary(entry), PrepareJointOperationV2.Response)
        prepare = dict(file=entry['file'], success=msg.success, reason=msg.reason, elapsed_s=msg.elapsed_s)
        continue
    name, _, kind = boundary.rpartition('_')
    if name not in SERVICES or kind not in ('request', 'response', 'terminal'):
        continue
    raw = raw_boundary(entry)
    if kind == 'terminal':
        value = json.loads(raw)
        if isinstance(value, dict) and 'request_id' in value:
            terminals[(name, value['request_id'])].append(
                dict(value=value, file=entry['file'], monotonic_ns=entry['monotonic_ns']))
        continue
    msg = deserialize_message(raw, SERVICES[name].Request if kind == 'request' else SERVICES[name].Response)
    assert msg.model_sha256 == model
    if kind == 'request':
        occurrences[name][msg.request_id] += 1
        request = dict(request_id=msg.request_id, snapshot_id=msg.snapshot_id,
                       file=entry['file'], raw_sha256=entry['sha256'], budget_s=msg.budget_s,
                       monotonic_ns=entry['monotonic_ns'], occurrence=occurrences[name][msg.request_id])
        if hasattr(msg, 'scene_cdr'):
            assert digest(bytes(msg.scene_cdr)) == msg.scene_sha256
            request.update(scene_sha256=msg.scene_sha256, scene_cdr_bytes=len(msg.scene_cdr))
        requests[name].append(request)
        pending[name][msg.request_id].append(request)
        continue
    # The same logical local request can recur; use ordered occurrences, not a
    # global uniqueness assumption. Identity fields still have to agree.
    request = pending[name][msg.request_id].popleft()
    assert msg.snapshot_id == request['snapshot_id']
    if hasattr(msg, 'scene_sha256'):
        assert msg.scene_sha256 == request['scene_sha256']
    diagnostic = json.loads(msg.diagnostics_json)
    row = dict(consumer=name, request=request, response_file=entry['file'],
               response_raw_sha256=entry['sha256'], response_monotonic_ns=entry['monotonic_ns'],
               model_sha256=msg.model_sha256, complete=msg.complete, reason=msg.reason,
               elapsed_s=msg.elapsed_s, diagnostics=diagnostic,
               scene_sha256=getattr(msg, 'scene_sha256', None),
               success=getattr(msg, 'success', None), checked_states=getattr(msg, 'checked_states', None),
               boundary_interval_s=(entry['monotonic_ns']-request['monotonic_ns'])/1e9)
    if name in ('atlas_ik', 'aperture_ik'):
        timing = diagnostic['timings_s']
        cache = diagnostic['scene_cache']
        assert type(cache['hit']) is bool and cache['retained_scenes'] <= 1
        assert all(v >= 0 for v in timing.values())
        assert sum(timing.values()) <= msg.elapsed_s + 1e-6
        if cache['hit']:
            assert timing['scene_decode'] == timing['scene_build'] == 0
        row['scene_preparation_s'] = sum(timing[k] for k in ('scene_lookup', 'scene_decode', 'scene_build'))
    responses.append(row)

summaries = {}
for name in SERVICES:
    rows = [row for row in responses if row['consumer'] == name]
    ids = {row['request']['file'] for row in rows}
    assert len(ids) == len(rows)
    missing = [dict(request=request, terminals=[terminal for terminal in
                terminals[(name, request['request_id'])]
                if terminal['monotonic_ns'] >= request['monotonic_ns']])
               for request in requests[name] if request['file'] not in ids]
    stage_values = defaultdict(list)
    for row in rows:
        diagnostic = row['diagnostics']
        for stage, value in diagnostic.get('timings_s', {}).items():
            stage_values[stage].append(value)
        for stage, value in diagnostic.items():
            if stage.endswith('_s') and type(value) in (int, float):
                stage_values[stage].append(value)
    summary = dict(requests=len(requests[name]), responses=len(rows), requests_without_response=missing,
                   repeated_request_id_counts={key:value for key, value in occurrences[name].items() if value > 1},
                   elapsed_s=stats([row['elapsed_s'] for row in rows]),
                   boundary_interval_s=stats([row['boundary_interval_s'] for row in rows]),
                   stages={key:stats(values) for key, values in stage_values.items()},
                   reasons=dict(Counter(row['reason'] for row in rows)),
                   complete_count=sum(row['complete'] for row in rows),
                   responses_over_request_budget=sum(row['elapsed_s'] > row['request']['budget_s'] for row in rows),
                   distinct_reported_scene_hashes=len({row['scene_sha256'] for row in rows if row['scene_sha256']}),
                   diagnostics_fields=sorted(set().union(*(row['diagnostics'] for row in rows))))
    cached = [row for row in rows if 'scene_cache' in row['diagnostics']]
    if cached:
        hits = [row for row in cached if row['diagnostics']['scene_cache']['hit']]
        misses = [row for row in cached if not row['diagnostics']['scene_cache']['hit']]
        summary['cache'] = dict(diagnostic_rows=len(cached), hits=len(hits), misses=len(misses),
            hit_fraction=len(hits)/len(cached), positive_scene_build_rows=sum(row['diagnostics']['timings_s']['scene_build'] > 0 for row in cached),
            maximum_retained_scenes=max(row['diagnostics']['scene_cache']['retained_scenes'] for row in cached),
            maximum_retained_cdr_bytes=max(row['diagnostics']['scene_cache']['retained_cdr_bytes'] for row in cached),
            preparation_s=stats([row['scene_preparation_s'] for row in cached]),
            hit_elapsed_s=stats([row['elapsed_s'] for row in hits]),
            miss_elapsed_s=stats([row['elapsed_s'] for row in misses]),
            all_hit_decode_and_build_zero=all(row['diagnostics']['timings_s']['scene_decode'] == row['diagnostics']['timings_s']['scene_build'] == 0 for row in hits))
    else:
        summary['cache'] = dict(diagnostic_rows=0, status='not_observed',
            reason='This service exposes no scene_cache, separate scene_decode or scene_build field.')
    summaries[name] = summary

trace = load(CASE / 'driver/prepare_trace.json')
trace_values = defaultdict(list)
for row in trace:
    if isinstance(row, list) and len(row) >= 4 and row[0] == 'timing':
        trace_values[(row[1], row[2])].append(row[3])
root_and_consumer_timing = [dict(category=key[0], name=key[1], **stats(values))
    for key, values in trace_values.items() if key[0] == 'root' or key[1] in
    ('atlas_augmentation', 'local_paths', 'carry_connection', 'align_connection', 'candidate_scenes')]
assert prepare and prepare['success'] and prepare['reason'] == 'PLAN_READY'
result = dict(schema='live-scene-cache-analysis-v1', case='coverage1', completed_outcome=case['outcome'],
              product_revision=case['revision'], model_sha256=model, installed_binary=str(binary),
              installed_binary_sha256=binary_sha, runtime_package_shares=launch['package_shares'],
              capture_boundary_counts=dict(boundary_counts), consumers=summaries,
              prepare_response=prepare, root_and_consumer_timing=root_and_consumer_timing,
              excluded_boundaries={'connection_check_response': boundary_counts['connection_check_response'],
                                   'certification_response': boundary_counts['certification_response']},
              scope='Recorded response diagnostics for four named services; no metrics scan, ROS initialization, native replay, simulation or old/new live experiment.')
(OUT/'rows.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in responses))
(OUT/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
read(__file__)
manifest = dict(schema='live-scene-cache-analysis-inputs-v1',
    analyzed_at=datetime.datetime.now().astimezone().isoformat(), inputs=inputs,
    outputs={name:digest((OUT/name).read_bytes()) for name in ('rows.jsonl','summary.json')},
    command=[str(WORK/'scripts/production/run.sh'),'/usr/bin/nice','-n','19','/usr/bin/python3',str(Path(__file__).resolve())],
    decoder_only=True, requests_decoded=sum(len(value) for value in requests.values()),
    responses_decoded=len(responses), stored_and_raw_boundary_sha_verified=True)
(OUT/'input_manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
print(json.dumps({name:dict(requests=value['requests'], responses=value['responses'],
                           cache=value['cache'], elapsed_total_s=value['elapsed_s']['total_s'])
                  for name, value in summaries.items()}, indent=2))
