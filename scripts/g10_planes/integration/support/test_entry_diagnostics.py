"""Replay archived grid IDs and independent optical controls. No motion is requested."""
from dataclasses import replace
import csv
import json
import os
from pathlib import Path
from time import monotonic

import numpy as np
import pytest

from g10_planes.elevation.entry_fixtures import control, control_snapshot
from g10_planes.elevation.entry_layers import propose_layers
from g10_planes.integration.support.entry_diagnostics import (
    VolumeCounts, identity, inspect_window, raised_report, verdict,
)
from g10_planes.integration.support.entry_export import export


def test_stale_source_and_fractional_overlap():
    snapshot = control_snapshot(control('flat', False)[1])
    counts = VolumeCounts(snapshot)
    layers = propose_layers(snapshot)
    inactive = replace(snapshot.volume, active=(False,) + tuple(snapshot.volume.active[1:]))
    raw = VolumeCounts(replace(snapshot, volume=inactive)).raw
    assert raw[0,0,0] == 3 and counts.raw[0,0,0] == 0
    changed = replace(layers, source=replace(layers.source, map_revision=99))
    with pytest.raises(ValueError, match='STALE_CANDIDATE'):
        inspect_window(snapshot, changed, counts, {})
    x, y, z = counts.origin
    # The top occupied slab ends at .77 m. A 0.1 mm overlap must still block.
    values = counts.query(np.array([[x+.125,y+.100,z+.78],[x+.125,y+.100,z+.7799],
                                    [x+.125,y+.100,z+.85]]), np.array([.25,.20,.02]))
    assert verdict(values,0)['status'] == 'missing'
    assert verdict(values,1)['occupied'] == 500
    assert verdict(values,2)['outside'] and verdict(values,2)['status'] == 'rejected'


def _raised():
    root = Path(os.environ.get('ENTRY_RAISED', Path(os.environ['evidence']) /
                'entry-execution-20261226/E3A/score/raised/native'))
    return raised_report(root)


@pytest.mark.parametrize('name,axis,status', [
    ('below','support','proved'), ('guard','support','missing'), ('body','body','missing'),
    ('release','release','missing'), ('tool','tool','rejected'), ('withdraw','withdrawal','rejected'),
])
def test_unknown_position(name, axis, status):
    if 'evidence' not in os.environ:
        pytest.skip('requires archived native trial')
    result = _raised()
    sample = result['controls'][name]
    assert sample['axes'][axis] == status
    assert sample['native'] == 'unknown_above_floor'
    assert max(sample['hot_s']) <= .25
    assert sample['guaranteed_m2'] <= result['positive']['support']['guaranteed_m2']
    assert not sample['execution_permit']
    if name == 'below':
        assert sample['axes']['tool'] == sample['axes']['withdrawal'] == 'passed'
        assert sample['guaranteed_m2'] == pytest.approx(.188)
    if name in ('body','guard','release'):
        assert sample['axes']['tool'] == sample['axes']['withdrawal'] == 'not_evaluated'


def test_all_grids(tmp_path):
    if not all(k in os.environ for k in ('survey','CE')):
        pytest.skip('requires R1948 survey and frozen directed examples')
    out = Path(os.environ.get('ENTRY_OUT', tmp_path))
    refs = json.loads((Path(os.environ['CE'])/'reach_near.json').read_bytes())
    started = monotonic()
    export(Path(os.environ['survey']), refs, out)
    saved = json.loads((out/'entry.json').read_bytes())
    rows = saved['requests']
    assert len(rows) == 135
    assert sum(r['windows'] for r in rows) == 2447384
    assert sum(r['nominal_excluded'] for r in rows
               if r['case_id']=='carryon' and r['pose_id'] != 'auto') == 104824
    with (Path(os.environ['survey'])/'columns.csv').open() as stream:
        columns = list(csv.DictReader(stream))
    unknown = np.zeros((197,149), bool)
    for c in columns:
        unknown[int(c['y']),int(c['x'])] = not int(c['occupied']) and int(c['active']) > int(c['known'])
    cases = {}
    keys = set()
    for row in rows:
        assert row['windows'] == row['first']['unknown_above_floor']
        assert row['status'] == 'no_admitted_candidate' and not row['motion_calls']
        with np.load(out/row['trace']) as trace:
            assert len(trace['candidate_id']) == row['windows']
            assert int(trace['excluded'].sum()) == row['nominal_excluded']
            for candidate in row['candidates']:
                i, = np.flatnonzero(trace['candidate_id'] == candidate['candidate_id'])
                assert trace['yaw_deg'][i] == candidate['yaw_deg']
                assert bool(trace['excluded'][i]) == (candidate['reach'] == 'excluded')
                window = candidate['window']
                (x,y), (w,h) = window['bounds']
                count = int(unknown[y:y+h,x:x+w].sum())
                assert window['unknown'] == count <= window['no_occupied_top']
                assert ('top' in candidate['observation_gaps']) == bool(count)
                assert candidate['support']['field_status'] == 'not_evaluated'
                assert 'load_evidence' in candidate['support']['missing']
                assert not candidate['rescan_can_qualify'] and not candidate['execution_permit']
                assert candidate['tool'] == candidate['withdrawal'] == 'not_evaluated'
                assert candidate['key'] == identity(candidate) and candidate['key'] not in keys
                keys.add(candidate['key'])
                if row['case_id']=='carryon' and row['pose_id'] != 'auto':
                    for tag in candidate['labels']:
                        cases[f"{candidate['pose']}-{candidate['yaw_deg']} {tag}"] = candidate
    for name, item in refs['poses'].items():
        center = np.array(cases[name]['center_container'])*1000
        np.testing.assert_allclose(center, item['center_mm'], atol=1e-7)
    front, back = (cases[f'WDH-{d} entry'] for d in (0,180))
    assert front['center_container'] == back['center_container'] and front['key'] != back['key']
    assert front['window']['unknown'] == 254 and front['window']['no_occupied_top'] == 261
    assert front['entry'] and back['entry']
    assert cases['WDH-0 near20']['window']['areas_m2']['20'] == pytest.approx(.1576)
    assert cases['WHD-180 near20']['window']['areas_m2']['20'] == pytest.approx(.1233)
    for name in ('HWD-270 all','DWH-90 all'):
        item = cases[name]
        assert item['reach'] == 'excluded' and not item['entry']
        assert item['support']['verdict'] == 'missing'
    (out/'timing.json').write_text(json.dumps(dict(full_readback_s=monotonic()-started,
        requests=len(rows), details=len(keys), windows=sum(r['windows'] for r in rows))))
