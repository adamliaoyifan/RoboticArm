"""A complete position window permits only a position replay."""
import hashlib
import json

import pytest

from decision_window_fixture import collect, observed_source
from packing_cases import capabilities, import_case
from packing_cases.archive import canonical
from packing_cases.measurement import replay_history
from packing_failure import main


def cli(args):
    return main(list(map(str, args)))


def test_position_replay_and_binding_to_original_files(tmp_path):
    source = observed_source('canonical', 'priority', 16, position_ranker=lambda w: w.native_order[::-1])
    collect(source, tmp_path)
    root, = [p.parent for p in tmp_path.glob('*/events.jsonl')]
    case, result = tmp_path / 'case', tmp_path / 'rank'
    assert cli(['import', '--run', root, '--out', case]) == 0
    assert cli(['inspect', '--case', case]) == 0
    report = json.loads((case / 'case.json').read_text())
    assert report['capabilities']['ranking']['status'] == 'available'
    assert report['capabilities']['prepare']['status'] == 'not_evaluated'
    assert cli(['rank', '--case', case, '--out', result]) == 0
    windows = json.loads((result / 'rank.json').read_text())['windows']
    assert [len(w['policy_order']) for w in windows] == [16, 8]
    assert all(w['native_order'] == w['policy_order'] for w in windows)
    assert windows[0]['policy_order'][::-1][:8] == windows[0]['original_dispatch']
    assert cli(['rank', '--case', case, '--out', result]) != 0
    (root / 'events.jsonl').write_bytes(b'')
    assert cli(['inspect', '--case', case]) != 0


@pytest.mark.parametrize('damage', ['future', 'request', 'missing_id', 'hash'])
def test_altered_whole_window_is_rejected(tmp_path, damage):
    collect(observed_source('batched', 'legacy', 8), tmp_path)
    path, = tmp_path.glob('*/events.jsonl')
    events = [json.loads(line) for line in path.read_bytes().splitlines()]
    row = next(e for e in events if e['event_type'] == 'decision_window')
    if damage == 'future':
        row['observation']['observation_stamp_ns'] += 1
    elif damage == 'request':
        row['request_id'] = 'wrong-request'
    elif damage == 'missing_id':
        del row['positions'][0]
    else:
        del row['window_sha256']
    raw = b''.join(canonical(e) + b'\n' for e in events)
    path.write_bytes(raw)
    health = path.with_name('health.json')
    health.write_bytes(canonical(dict(json.loads(health.read_text()),
        bytes=len(raw), total_bytes=len(raw), events_sha256=hashlib.sha256(raw).hexdigest())))
    with pytest.raises(ValueError):
        import_case(path.parent)


def test_legacy_map_is_never_upgraded_to_replay(tmp_path):
    root = tmp_path / 'C1'
    root.mkdir()
    scene = {'static_transforms': []}
    header = dict(schema='packing_case_v1', case_id='R5', missing=['measurement'], source={},
                  scene=scene, scene_sha256=hashlib.sha256(canonical(scene)).hexdigest())
    payload = b'archived'
    body = dict(header=header, map_sha256=hashlib.sha256(payload).hexdigest())
    (root / 'manifest.json').write_bytes(canonical(dict(body,
        sha256=hashlib.sha256(canonical(body)).hexdigest())))
    (root / 'map.npz').write_bytes(payload)
    case = tmp_path / 'case'
    assert cli(['import', '--run', root, '--out', case]) == 0
    status = json.loads((case / 'case.json').read_text())['capabilities']
    assert status['map']['missing'] == ['transform']
    assert status['ranking']['status'] == status['prepare']['status'] == 'not_evaluated'
    assert cli(['rank', '--case', case, '--out', tmp_path / 'rank']) != 0
    (root / 'map.npz').write_bytes(b'damaged')
    with pytest.raises(ValueError):
        import_case(root)


def test_no_future_or_missing_measurement_history():
    with pytest.raises(ValueError, match='CUTOFF'):
        replay_history(['box', 1], 10, [{'stamp_ns': 11}], {})
    with pytest.raises(ValueError, match='CUTOFF'):
        replay_history(['box', 1], 10, [], {})
    status = capabilities({'world_checkpoint', 'sensor_state', 'pickup_domain'})
    assert status['measurement']['missing'] == ['measurement_history']
    assert status['branch']['missing'] == ['physical_properties']
