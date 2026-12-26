"""Adversarial readback on copied controlled files, plus a live grid with valid targets."""
import csv
import gzip
import json
import os
from pathlib import Path
import shutil

import pytest

from g10_planes.integration.support.audit_entry import field_target_status, grid_cell
from g10_planes.integration.support.audit_entry_route import audit_path, sealed
from g10_planes.integration.support.audit_held import EndpointModel, read, s20_model
from g10_planes.integration.support.held_scene import known_geometry
from g10_planes.integration.support.r1948 import _save_grid
from g10_planes.integration.support.selection import empty_map, select
from g10_planes.integration.support.workload import INNER, sizes


@pytest.fixture(scope='module')
def original(tmp_path_factory):
    if 'evidence' not in os.environ:
        pytest.skip('requires a sealed baseline run')
    path = Path(os.getenv('ENTRY_REFERENCE',Path(os.environ['evidence'])/
                'entry-execution-20261226/baseline'))/'world0/native'
    model = EndpointModel(*s20_model(),position_tolerance_m=.002,orientation_tolerance_rad=.02)
    output = Path(os.environ.get('ENTRY_OUT',tmp_path_factory.mktemp('campaign')))/'controls'
    output.mkdir()
    return path, model, sealed(path,model), output


def test_sealed_success(original):
    path, model, records, _ = original
    row = read(path/'direct-WDH-0/outcome.json')
    assert row['complete']
    assert audit_path(path,model,records,row) == read(path/'direct-WDH-0/path.json')['digest']


@pytest.mark.parametrize('fault', ['missing_leg','joint_order','wrong_joint','stale_map',
    'changed_attachment','duplicate_release','old_frame','expired','different_target',
    'missing_sample','bad_arrival','early_confirmation','stale_query','wrong_start'])
def test_corrupt_archive(original, tmp_path, fault):
    path, model, records, output = original
    source = path/'direct-WDH-0'
    folder = tmp_path/source.name
    shutil.copytree(source,folder)
    shutil.copy(path/'carryon-initial.json',tmp_path)
    shutil.copy(path/'manifest.json',tmp_path)
    for f in path.glob('*.cdr'):
        (tmp_path/f.name).symlink_to(f)
    (tmp_path/'rest').symlink_to(path/'rest',target_is_directory=True)
    row = read(folder/'outcome.json')
    assert audit_path(tmp_path,model,records,row)
    initial = read(folder/'initial.json')
    route = read(folder/'path.json')
    feedback = read(folder/'feedback.json')
    events = feedback['events']
    if fault == 'missing_leg':
        route['legs'].pop()
    elif fault == 'joint_order':
        route['legs'][1]['joint_names'].reverse()
    elif fault == 'wrong_joint':
        route['legs'][0]['knots'][1]['positions'][0] += .02
    elif fault == 'stale_map':
        initial['map']['content_sha256'] = '0'*64
    elif fault == 'changed_attachment':
        initial['box_from_tcp']['translation'][0] += .02
    elif fault == 'duplicate_release':
        feedback['events'].append(next(e for e in feedback['events'] if e['event']=='release_command'))
    elif fault == 'old_frame':
        feedback['observation']['raw']['stamp_ns'] = feedback['release_ns']-1
    elif fault == 'expired':
        row['prepare_s'] = 35.01
        row['wall_s'] = 36.
    elif fault == 'different_target':
        row['target']['translation'][1] += .01
    elif fault == 'missing_sample':
        events.remove(next(e for e in events if e['event']=='feedback'))
    elif fault == 'bad_arrival':
        next(e for e in events if e['event']=='arrived')['actual_q'][0] += .1
    elif fault == 'early_confirmation':
        index = next(i for i,e in enumerate(events) if e['event']=='release_command')
        events[index:index+2] = reversed(events[index:index+2])
    elif fault == 'stale_query':
        feedback['observation']['next_query']['map_revision'] = initial['map']['map_revision']
    elif fault == 'wrong_start':
        start = read(tmp_path/'carryon-initial.json')
        start['box_from_tcp']['translation'][0] = -.02
        (tmp_path/'carryon-initial.json').write_text(json.dumps(start))
        shutil.copy(tmp_path/'carryon-initial.json',output/(fault+'.json'))
        with pytest.raises(AssertionError):
            audit_path(tmp_path,model,records,row,w_mm=-20)
        return
    for name, content in [('path',route),('feedback',feedback),('initial',initial),('outcome',row)]:
        dest = folder/(name+'.json')
        if content != read(dest):
            dest.write_text(json.dumps(content))
            shutil.copy(dest,output/(fault+'.json'))
    with pytest.raises(AssertionError):
        audit_path(tmp_path,model,records,row)


def test_first_geometric_target_on_one_grid(tmp_path):
    snapshot = empty_map(inner=INNER)
    wdh = sizes()['carryon']
    diagnostics, csv_path = {}, tmp_path/'grid.csv.gz'
    targets = select(snapshot,wdh,pose_id='WDH',yaw_deg=0,geometry=known_geometry(wdh),
                     diagnostics=diagnostics,on_candidates=lambda rows: _save_grid(csv_path, rows))
    with gzip.open(csv_path,'rt') as stream:
        grid = {r['candidate_id']:r for r in csv.DictReader(stream)}
    assert targets
    check = next(c for c in diagnostics['checks'] if c['accepted'])
    t = targets[0]
    # This is an admission protocol test only. The synthetic grid cannot
    # establish a field qualification or produce a motion receipt.
    row = dict(source=snapshot.source.content_sha256,wdh=wdh,pose_id='WDH',yaw_deg=0,
        diagnostics=dict(checks=[check]),
        targets=[dict(translation=list(t.translation),quaternion_xyzw=list(t.quaternion_xyzw))],
        support=[dict(source_digest=snapshot.source.content_sha256,source_kind='controlled',
                     execution_permit=False,requested_bottom_z_container=t.translation[2]-wdh[2]/2)])
    row = json.loads(json.dumps(row))
    key = check['candidate_id']
    cells = {key:grid_cell(grid[key])}
    assert field_target_status(row,cells) == 'requires_field_qualification'
    for edit in (dict(first_reason='unknown_above_floor'), dict(volume_verified='False'),
                 dict(yaw_rad='3.141592653589793')):
        with pytest.raises(ValueError,match='UNBOUND_FIELD_TARGET'):
            field_target_status(row,{key:grid_cell(dict(grid[key],**edit))})
    row['targets'][0]['translation'][0] += .01
    with pytest.raises(ValueError,match='UNBOUND_FIELD_TARGET'):
        field_target_status(row,cells)
    row['targets'].clear()
    with pytest.raises(ValueError,match='INCOMPLETE_TARGET_BINDING'):
        field_target_status(row,cells)
