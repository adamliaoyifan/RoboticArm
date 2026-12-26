"""Cross-check archived and directed browser inputs against the frozen grid and traces."""
from copy import deepcopy
import json
import os
from pathlib import Path

import numpy as np
import pytest

from g10_planes.elevation.entry_fixtures import survey_snapshot
from g10_planes.elevation.entry_layers import entry_window, propose_layers
from g10_planes.integration.support.entry_diagnostics import identity, raised_report
from g10_planes.integration.support.visual import entry, export


@pytest.fixture(scope='module')
def inputs():
    if not all(k in os.environ for k in ('survey', 'CE', 'evidence')):
        pytest.skip('requires archived E3B diagnostics and E1B hypotheses')
    root = Path(os.getenv('ENTRY_INPUT', Path(os.environ['evidence'])/'entry-execution-20261226'))
    return (Path(os.environ['survey']), root/'E3B/score', root/'E1B/score/offsets',
            Path(os.environ['CE'])/'reach_near.json')


@pytest.mark.parametrize('fault', ['direction', 'model', 'source', 'position', 'bottom', 'attachment'])
def test_refuse_unbound_input(inputs, fault):
    field = entry.read(inputs[1]/'entry.json')
    row = field['requests'][0]['candidates'][0]
    offsets = {}
    if fault == 'direction':
        field['requests'].pop(1)
    elif fault == 'model':
        field['model'] = 'other'
    elif fault == 'source':
        row['source'] = 'stale'
    elif fault == 'position':
        other = field['requests'][0]['candidates'][1]
        offsets[('WDH', 0, 'entry')] = dict(target=other['center_container'], centerTool=row['tool_xyz_world'])
    elif fault == 'bottom':
        row['bottom_z_container'] += .01
    else:
        row['tcp_from_box']['translation'][0] += .02
    row['key'] = identity(row)
    with pytest.raises(ValueError):
        entry.field_requests(field, offsets)


def test_offset_transform(inputs):
    _, folder, offsets, ref = inputs
    world = entry.read(folder/'entry.json')['world_from_container']
    matrix = entry.Rotation.from_quat(world['quaternion_xyzw']).as_matrix()
    frozen = entry.read(ref)
    altered = deepcopy(frozen)
    altered['poses']['WDH-0 entry']['tool'][0][3] += .001
    with pytest.raises(ValueError, match='Shifted tool'):
        entry.offset_records(offsets, altered, matrix)
    altered = deepcopy(frozen)
    altered['model_sha256'] = 'wrong-model'
    with pytest.raises(ValueError, match='model'):
        entry.offset_records(offsets, altered, matrix)
    records = entry.offset_records(offsets, frozen, matrix)
    for yaw, shift in [(0, [-20, 0]), (180, [20, 0])]:
        record = records['WDH', yaw, 'entry']
        assert record['shift'] == shift and record['delta'] == [-20, 0, 0]
        assert record['ik'] == 'release_only' and record['gap'] < 0


def field_oracle(row, layers, unknown):
    window = entry_window(layers, center_xy_container=row['center_container'][:2],
                          footprint=row['extent'][:2], bottom_z_container=row['bottom_z_container'])
    x, y = window.origin_xy_cell
    h, w = window.unknown.shape
    missing = unknown[y:y+h,x:x+w]
    if 'no_occupied_top' in row['window']:
        assert missing.sum() == row['window']['unknown']
    kind = np.full(window.unknown.shape, 'l')
    for mask, code in [(window.masks[20], 'b'), (window.masks[0], 'c'),
                       (missing, 'u'), (window.above_bottom, 'a')]:
        kind[mask] = code
    assert row['window']['areas_m2'] == pytest.approx({str(k): v for k,v in window.areas_m2.items()})
    return ''.join(kind.T.ravel())


def native_columns(survey):
    volume = np.frombuffer((survey/'native.bin').read_bytes(), 'u1').reshape(159, 197, 149)
    hit = volume == 2
    level = np.where(hit.any(axis=0), 159-hit[::-1].argmax(axis=0), 0)
    unknown = (level == 0) & ((volume == 0).any(axis=0) | (volume == 3).all(axis=0))
    return level, unknown


def archive_oracle(survey, level, unknown):
    masks = {}
    for name, size in entry.sizes().items():
        for line in (survey/name/'requests.jsonl').read_text().splitlines():
            row = json.loads(line)
            pose = row['pose_id']
            if pose == 'auto':
                continue
            best = row['diagnostics']['best_rejected']
            extent = np.array([size['WDH'.index(axis)] for axis in pose])
            lo = np.round((best['center_container'] - extent/2)*1000 - export.ORIGIN, 6)
            x, y = np.floor(lo[:2]/10).astype(int)
            u, v = np.ceil((lo[:2]+extent[:2]*1000)/10).astype(int)
            kind = np.where(unknown[y:v,x:u], 'u', np.where(level[y:v,x:u]*10 == lo[2], 'c', 'l'))
            key = name+'/'+pose
            codes = ''.join(kind.T.ravel())
            assert masks.setdefault(key, codes) == codes
    assert len(masks) == 60
    return masks


def test_export_replay(inputs, tmp_path):
    survey, folder, offsets, reference = inputs
    out = Path(os.environ.get('ENTRY_OUT', tmp_path))
    new, old = out/'new-view', out/'old-view'
    old.mkdir()
    new.mkdir()
    export.export(survey, old/'R1948.html')
    level, unknown = native_columns(survey)
    (old/'oracle.json').write_text(json.dumps(archive_oracle(survey, level, unknown)))
    field_path = Path(os.environ.get('ENTRY_FIELD', folder/'entry.json'))
    data = entry.export(*inputs, new/'R1948.html', field_path=field_path)
    layers = propose_layers(survey_snapshot(survey))
    original = entry.read(field_path)
    expected = {}
    rows = {row['key']: row for r in original['requests'] for row in r['candidates']}
    for case in data['cases']:
        assert len(case['requests']) == 9
        for request in case['requests']:
            for p in request['rows']:
                row = rows[p['key']]
                center = np.asarray(row['center_container'])*1000
                np.testing.assert_allclose(p['base'] + np.array(p['extent'])/2, center-export.ORIGIN, atol=1e-6)
                assert p['entry'] == row['entry']
                assert p['bottom'] == pytest.approx(row['bottom_z_container']*1000)
                assert p['inward'] == pytest.approx(center[0]+745)
                expected[p['key']] = dict(grid=row['grid'], id=row['candidate_id'], pose=row['pose'],
                    yaw=row['yaw_deg'], mask=field_oracle(row, layers, unknown), areas=row['window']['areas_m2'],
                    bottom=p['bottom'], inward=p['inward'], base=p['base'], extent=p['extent'])
    assert len(data['cases']) == 15 and len(expected) == len(rows) == 250
    front = data['cases'][0]['requests'][0]['rows'][0]
    assert expected[front['key']]['mask'].count('u') == 254
    assert expected[front['key']]['mask'].count('l') == 795
    (new/'oracle.json').write_text(json.dumps(expected))
    control = raised_report(folder/'raised/native')
    assert entry.read(folder/'raised.json') == control
    assert data['control']['guardXY'] == [200, -120]
    assert data['control']['guaranteed'] == pytest.approx(188000)
    assert data['cases'][0]['requests'][0]['rows'][0]['inward'] == 405
