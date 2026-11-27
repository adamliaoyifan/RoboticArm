#!/usr/bin/env python3
"""Capture only completed seed1 box1; never open later payloads or sequences."""
import gzip
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = HERE.parents[1]
RUN = HERE.parent / 'seed1'
DIGEST = '4979babb2614f2f667fe82bf3997c8fd0887ce41d177ad6831e4c2f2ab42f1d9'


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    sources = []

    def save(relative, raw, source, scope, source_sha=None):
        target = HERE / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open('xb') as stream:
            stream.write(raw)
        sources.append(dict(snapshot=relative, sha256=sha(raw), bytes=len(raw),
            source=str(source), source_sha256=source_sha or sha(raw), scope=scope))

    def copy_record(directory, row, group):
        source = directory / row['file']
        raw = source.read_bytes()
        assert sha(raw) == row.get('stored_sha256', row['sha256'])
        payload = gzip.decompress(raw) if row['file'].endswith('.gz') else raw
        assert len(payload) == row['bytes'] and sha(payload) == row['sha256']
        save(group + '/' + row['file'], raw, source, 'verbatim completed-box record')

    driver_path = RUN / 'driver/manifest.json'
    driver_raw = driver_path.read_bytes()
    driver = json.loads(driver_raw)
    done = driver['completed_boxes'][0]
    cycle = driver['cycles'][0]
    assert done['index'] == cycle['index'] == 1
    assert done['success'] and cycle['status'] == 'complete' and cycle['placed']
    assert done['plan_digest'] == cycle['plan_digest'] == DIGEST
    records = [r for r in driver['records'] if cycle['begin'] <= r['wall_monotonic'] <= cycle['end']
        and r['file'].endswith(('_prepare_request.cdr', '_prepare_response.cdr',
                                '_execute_goal.cdr', '_execute_result.cdr'))]
    assert len(records) == 4
    stages = [r for r in driver['stages'] if r['stage'].startswith('box1_')]
    snapshot = dict(records=records, stages=stages, completed_boxes=[done], cycles=[cycle])
    save('driver_manifest.json', (json.dumps(snapshot, indent=2)+'\n').encode(), driver_path,
         'projection: box1 records, stages, completed row and closed cycle only', sha(driver_raw))
    for row in records:
        copy_record(RUN / 'driver', row, 'driver')

    boundary_path = RUN / 'runtime/prepare/boundaries.jsonl'
    boundary_raw = bytearray()
    journal = []
    # Stop on the FIRST completed Prepare response, without reading a later line.
    with boundary_path.open('rb') as stream:
        for line in stream:
            row = json.loads(line)
            boundary_raw.extend(line)
            journal.append(row)
            if row['boundary'] == 'prepare_response':
                break
    assert journal[-1]['boundary'] == 'prepare_response'
    assert sum(r['boundary'] == 'prepare_request' for r in journal) == 1
    response = next(r for r in records if r['file'].endswith('_prepare_response.cdr'))
    assert journal[-1]['monotonic_ns']/1e9 <= response['wall_monotonic']
    save('prepare_boundaries_prefix.jsonl', bytes(boundary_raw), boundary_path,
         'exact byte prefix through first prepare_response; source SHA refers to prefix only')
    for row in journal:
        if row['boundary'] in ('local_candidate_prefilter', 'local_prefilter'):
            copy_record(RUN / 'runtime/prepare', row, 'prefilter')

    directories = list((RUN / 'runtime/execution').glob('*_' + DIGEST[:16]))
    assert len(directories) == 1
    execution = directories[0]
    raw = (execution / 'manifest.json').read_bytes()
    manifest = json.loads(raw)
    assert manifest['phase'] == 'COMPLETE'
    checks = [r for r in manifest['records'] if r['file'].endswith('check_prepared_request.gz')]
    assert checks
    projection = {k:v for k,v in manifest.items() if k != 'records'}
    projection['records'] = checks
    save('execution_manifest.json', (json.dumps(projection, indent=2)+'\n').encode(), execution/'manifest.json',
         'closed execution owner: COMPLETE state and all CheckPrepared requests only', sha(raw))
    for row in checks:
        copy_record(execution, row, 'execution')

    bundle_path = BASE / 'contract/dispatch_bundle.json'
    bundle_raw = bundle_path.read_bytes()
    bundle = json.loads(bundle_raw)
    assert bundle['product_revision'] == '6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd'
    workspace = Path(bundle['workspace'])
    evidence_path = workspace / 'scripts/production/packing_diagnosis/evidence.py'
    raw = evidence_path.read_bytes()
    assert bundle['protected_files'][str(evidence_path)] == sha(raw)
    save('frozen_evidence.py', raw, evidence_path, 'verbatim frozen pure offline record/interval helper')
    timing_path = HERE.parent / 'analysis_prepare/analyze_completed_prepare.py'
    save('captured_timing_helper.py', timing_path.read_bytes(), timing_path,
         'verbatim offline timing helper; only summarize/self_check are invoked')
    launch_path = RUN / 'runtime/launch.json'
    launch_raw = launch_path.read_bytes()
    launch = json.loads(launch_raw)
    save('launch.json', launch_raw, launch_path, 'verbatim current case launch provenance')
    scene_path = Path(launch['resolved']['scene_tf_config'])
    scene_raw = scene_path.read_bytes()
    assert bundle['protected_files'][str(scene_path)] == sha(scene_raw)
    save('scene.yaml', scene_raw, scene_path, 'verbatim active frozen scene')
    capture = dict(schema='seed1-completed-box1-capture-v1', product_revision=bundle['product_revision'],
        workspace=str(workspace), run=str(RUN), plan_digest=DIGEST,
        dispatch_bundle=dict(path=str(bundle_path), sha256=sha(bundle_raw)),
        completed_prefix=[done], cycle_cutoff_host_s=cycle['end'],
        journal_cutoff_host_s=journal[-1]['monotonic_ns']/1e9,
        execution_directory=str(execution), execution_check_count=len(checks), sources=sources,
        scope='Only completed box1 payloads; no generator, future payload, native execution or ROS node.',
        capture_failures=[])
    with (HERE/'capture.json').open('x') as stream:
        json.dump(capture, stream, indent=2)
        stream.write('\n')
    print(json.dumps(dict(snapshots=len(sources), completed_digest=DIGEST,
        journal_rows=len(journal), execution_checks=len(checks))))


if __name__ == '__main__':
    main()
