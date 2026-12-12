"""Read-only import of supported production, synthetic and historical captures."""
from pathlib import Path

from .admission import gazebo, newton
from .archive import Inputs, canonical, inspect_case, sha, write_result
from .measurement import pickups


# These capabilities are independent. An execution receipt is a historical
# observation and says nothing about whether a new action could be issued.
REQUIRED = {
    'map': ('verified_map', 'transform'),
    'admission': ('verified_map', 'transform', 'admission_replay'),
    'ranking': ('complete_window', 'window_digest'),
    'measurement': ('measurement_history', 'pickup_domain'),
    'prepare': ('verified_map', 'transform', 'measurement_history', 'pickup_domain',
                'robot_state', 'prepare_request', 'configuration'),
    'original_action': ('execution_receipt',),
    'branch': ('world_checkpoint', 'physical_properties', 'sensor_state'),
}


def capabilities(verified):
    result = {}
    for name, requirements in REQUIRED.items():
        missing = [key for key in requirements if key not in verified]
        result[name] = dict(status='not_evaluated' if missing else 'available', missing=missing)
    return result


def _historical_map(inputs, directory):
    manifest = inputs.json(directory / 'manifest.json')
    identity = manifest.pop('sha256')
    if sha(canonical(manifest)) != identity:
        raise ValueError('C1_MANIFEST_MISMATCH')
    inputs.read(directory / 'map.npz', manifest['map_sha256'])
    header = manifest['header']
    if header['schema'] != 'packing_case_v1' or sha(canonical(header['scene'])) != header['scene_sha256']:
        raise ValueError('C1_SCENE_MISMATCH')
    summary = dict(case_id=header['case_id'], source=header['source'], missing=header['missing'],
                   stage='map_diagnostics', case_sha256=identity)
    if directory != inputs.root:
        result = inputs.json('result.json')
        if any(result[k] != v for k, v in summary.items()):
            raise ValueError('C1_SUMMARY_MISMATCH')
    return summary, bool(header['scene'].get('static_transforms'))


def _windows(inputs):
    from luggage_planning.joint_operation.decision_window import read_decisions
    inputs.read('health.json')
    inputs.read('events.jsonl')
    for path in (inputs.root / 'objects').glob('*.json.gz'):
        inputs.read(path)
    records = read_decisions(inputs.root)
    return dict(request_id=records[0]['request_id'], windows=[
        dict(batch_index=r['batch_index'], window_sha256=r['window_sha256'],
             positions=len(r['positions']), dispatched=len(r['dispatched']),
             pending=len(r['pending']), exhausted=r['exhausted']) for r in records])


def import_case(root):
    """Select only a known source format. Never import code from an archive."""
    inputs = Inputs(root)
    root = inputs.root
    verified = set()
    if (root / 'events.jsonl').is_file():
        kind, details = 'decision_collection', _windows(inputs)
        verified.update(('complete_window', 'window_digest'))
    elif (root / 'map.npz').is_file() or (root / 'case/map.npz').is_file():
        folder = root if (root / 'map.npz').is_file() else root / 'case'
        kind = 'C1'
        details, has_transform = _historical_map(inputs, folder)
        verified.add('verified_map')
        if has_transform:
            verified.add('transform')
    elif (root / 'admission').is_dir() and (root / 'result.json').is_file():
        kind, details = 'newton', newton(inputs, inputs.json('result.json'))
        verified.update(('verified_map', 'transform', 'admission_replay'))
    elif (root / 'failure_snapshots.json').is_file() and (root / 'driver/prepare_trace.json').is_file():
        kind, details = 'gazebo', gazebo(inputs)
        verified.update(('verified_map', 'transform', 'admission_replay', 'execution_receipt'))
    elif (root / 'live/event/pickup_records').is_dir() or (root / 'pickup_records').is_dir():
        event = root if (root / 'pickup_records').is_dir() else root / 'live/event'
        kind, details = 'pickup', pickups(inputs, event)
        verified.update(('measurement_history', 'pickup_domain'))
    else:
        raise ValueError('UNSUPPORTED_PACKING_ARCHIVE')
    return dict(schema='packing-failure-v1', kind=kind, source=str(root), files=inputs.files,
                capabilities=capabilities(verified), details=details)


def decision_records(case):
    from luggage_planning.joint_operation.decision_window import read_decisions
    if case['capabilities']['ranking']['status'] != 'available':
        raise ValueError('COMPLETE_POSITION_WINDOW_UNAVAILABLE')
    records = read_decisions(Path(case['source']))
    if [r['window_sha256'] for r in records] != [r['window_sha256'] for r in case['details']['windows']]:
        raise ValueError('INDEXED_DECISION_MISMATCH')
    return records
