"""Fixed-bottom controls through the native observer, S1, E2, and S2."""
from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import time

import pytest

from g10_planes.elevation.entry_fixtures import survey_snapshot
from g10_planes.elevation.entry_layers import propose_layers
from g10_planes.elevation.held_fixture import (
    INNER, build_observer, camera_frame, empty_map, integrate,
)
from g10_planes.elevation.held_views import observe_support, support_calibration
from g10_planes.elevation.support.entry_contact import FieldEvidence, evaluate_entry_contact
from g10_planes.elevation.support.fixtures import controlled_body, controlled_load
from g10_planes.integration.support.raised_case import PADS
from g10_planes.integration.support.workload import sizes
from luggage_mapping.height_evidence import build_height_evidence
from luggage_mapping.surface import freeze
from luggage_packing.held_support import Cell, Scenario, SupportSnapshot, evaluate_support


Z = .25975
STRIP = (('A', (0., -.24, .42, .24), Z),)
# Each 120 mm pad spans the entire 550 mm width. The seam is 120 mm wide.
PAIR = (('A', (-.30, -.18, .30, -.06), Z), ('B', (-.30, .06, .30, .18), Z))
HALVES = (('A', (-.30, -.22, .30, 0.), Z), ('B', (-.30, 0., .30, .22), Z))


def _step(path, binary, pads):
    """Keep both station poses fixed and raise B by 20 mm before capture."""
    initial = empty_map(INNER)
    cal = support_calibration(pads)
    frames = []
    for i, stamp in enumerate((100_000_000, 200_000_000, 300_000_000)):
        frame = camera_frame(initial.source, cal.stations[i % 2][1], stamp,
                             [(*pads[0][1], Z), (*pads[1][1], Z+.020)])
        frame['instance_ids'] = ['A' if y > 0 else 'B' for _, y, _ in frame['points_m']]
        frames.append(frame)
    (snapshot, inputs), = integrate(path, binary, initial, [frames])
    heights = build_height_evidence(snapshot, calibration=cal, **inputs)
    (path/'calibration.json').write_bytes(freeze(asdict(cal)))
    (path/'evidence.json').write_bytes(freeze(asdict(heights)))
    return snapshot, heights


@pytest.fixture(scope='module')
def output(tmp_path_factory):
    root = Path(os.environ['ENTRY_OUT']) if 'ENTRY_OUT' in os.environ else tmp_path_factory.mktemp('entry')
    directory = root/'contact'
    directory.mkdir()
    return directory


@pytest.fixture(scope='module')
def trials(output):
    binary = os.environ.get('HELD_VIEWS_EXECUTABLE') or build_observer(output/'observe_windows')
    inputs = {}
    for name, pads, box, center in (
            ('single', PADS['standard'], 'standard', (.18, -.12)),
            ('strip', STRIP, 'standard', (.21, 0.)),
            ('pair', PAIR, 'carryon', (0., 0.)),
            ('height', PAIR, 'carryon', (0., 0.)),
            ('halves', HALVES, 'carryon', (0., 0.))):
        path = output/name
        if name in ('height', 'halves'):
            scan, heights = _step(path, binary, pads)
        else:
            scan, heights, _ = observe_support(path, binary, pads=pads)
        index = propose_layers(scan, heights)
        wdh = sizes()[box]
        (path/'layers.json').write_bytes(freeze([asdict(p) for p in index.layers]))
        inputs[name] = dict(snapshot=scan, heights=heights, index=index,
                            center_xy_container=center, footprint=wdh[:2], bottom_z_container=.26,
                            size_wdh=wdh, bodies=tuple(controlled_body(i, b) for i, b, _ in pads),
                            load=controlled_load(wdh), scenarios=(Scenario(),))
    return inputs


def _check(output, name, origin, request):
    params = {k: v for k, v in request.items() if k not in ('snapshot', 'index', 'heights', 'field')}
    start = time.monotonic_ns()
    proof = evaluate_entry_contact(**request)
    elapsed = (time.monotonic_ns()-start)/1e6
    record = dict(fixture=origin, request=params, start_ns=start, ms=elapsed, proof=proof)
    (output/(name+'.json')).write_text(json.dumps(record, default=asdict, allow_nan=False))
    assert elapsed <= 250 and proof['execution_permit'] is False
    return proof


@pytest.mark.parametrize('name,origin,verdict,ratio', [
    ('full', 'single', 'proved', 1.), ('area60', 'strip', 'proved', .60),
    ('area59', 'strip', 'rejected', .59), ('split', 'pair', 'proved', .60),
])
def test_continuous_contact(output, trials, name, origin, verdict, ratio):
    request = trials[origin]
    if name == 'area59':
        request = dict(request, center_xy_container=(.21, .0225))
    result = _check(output, name, origin, request)
    assert result['verdict'] == verdict, result['reasons']
    assert result['source_kind'] == 'controlled' and result['field_status'] == 'not_evaluated'
    assert result['requested_bottom_z_container'] == result['bottom_z_container'] == .26
    assert result['layer_ids'] and result['support_ratio'] == pytest.approx(ratio, abs=1e-12)
    area = math.prod(request['footprint'])
    assert result['guaranteed_m2'] == pytest.approx(area*ratio)
    case = result['scenarios'][result['worst_scenario']]
    if name == 'split':
        assert len(result['layer_ids']) == 2
        for side in ('A', 'B'):
            patches = case['contact_xy_container'][side]
            assert sum((c-a)*(d-b) for a, b, c, d in patches) == pytest.approx(.30*area)
            assert case['reactions_n'][side] == pytest.approx([39.2434948125]*2)
            assert case['peak_pressure_pa'][side] == pytest.approx(39.2434948125/(.30*area))
        assert case['seam_m'] == pytest.approx(.12)
        assert case['mechanics'] == 'proved' and case['stability_margin_m'] > 0


@pytest.mark.parametrize('name,reason', [
    ('height', 'interference'), ('capacity', 'capacity:B'), ('pressure', 'pressure:A'),
    ('stability', 'tipping:B'), ('span', 'span'), ('com', 'com_boundary'),
])
def test_cross_box_fault(output, trials, name, reason):
    origin = 'height' if name == 'height' else 'pair'
    request = trials[origin]
    a, b = request['bodies']
    load = request['load']
    changes = {
        'height': {},
        'capacity': dict(bodies=(a, replace(b, remaining_n=20.))),
        'pressure': dict(bodies=(replace(a, max_pressure_pa=350.), b)),
        'stability': dict(bodies=(a, replace(b, base_xy_container=(-.3, .14, .3, .18)))),
        'span': dict(load=replace(load, max_span_m=.10)),
        'com': dict(load=replace(load, com_offsets_m=(0., 0., 0., .19))),
    }
    result = _check(output, name, origin, dict(request, **changes[name]))
    assert result['verdict'] == 'rejected' and reason in result['reasons'], result['reasons']


def test_rigid_step(output, trials):
    request = trials['halves']
    rigid = tuple(replace(b, compression_m=0., closure_m=0.) for b in request['bodies'])
    for bottom in (.26, .28):
        proof = _check(output, f'rigid-{bottom}', 'halves',
                       dict(request, bottom_z_container=bottom, bodies=rigid))
        assert proof['verdict'] != 'proved' and proof['support_ratio'] <= .50 + 1e-12
    # Even exact, error-free metrology of both halves cannot guarantee more than half.
    cells = tuple(Cell(b.base_xy_container, 'surface', z, z, b.instance_id)
                  for b, z in zip(rigid, (.26, .28)))
    exact = evaluate_support(center_xy_container=(0., 0.), footprint=(.55, .40),
                             snapshot=SupportSnapshot('rigid-control', cells, rigid, controlled=True),
                             bottom_z_container=.28, load=request['load'], scenarios=(Scenario(),))
    (output/'ideal-halves.json').write_bytes(freeze(exact))
    assert exact['verdict'] == 'rejected' and exact['support_ratio'] == pytest.approx(.50)


def test_worst_joint_scenario(output, trials):
    request = dict(trials['strip'], scenarios=(Scenario(), Scenario(dy_m=.0225)))
    result = _check(output, 'shift', 'strip', request)
    assert result['verdict'] == 'rejected' and result['worst_scenario'] == 1
    assert [c['support_ratio'] for c in result['scenarios']] == pytest.approx([.6, .59])


@pytest.mark.parametrize('name', ['snapshot', 'calibration', 'views', 'instance', 'load'])
def test_replaced_record(output, trials, name):
    request = trials['pair']
    heights = request['heights']
    a, b = request['bodies']
    repeated = tuple(replace(layer, hits=layer.hits[:1]*3) for layer in heights.layers)
    changes = {
        'snapshot': dict(snapshot=trials['height']['snapshot']),
        'calibration': dict(heights=replace(heights, calibration_digest='0'*64)),
        'views': dict(heights=replace(heights, layers=repeated)),
        'instance': dict(bodies=(a, replace(b, instance_id='C'))),
        'load': dict(load=controlled_load(sizes()['standard'])),
    }
    changed = dict(request, **changes[name])
    proof = _check(output, 'changed-'+name, 'pair', changed)
    assert proof['verdict'] == 'missing' and proof['missing']
    # An optical fixture and its own load catalogue cannot establish field authority.
    reference = FieldEvidence(request['snapshot'], (output/'pair/calibration.json').read_bytes(),
                              heights, request['size_wdh'], (a, b), request['load'], request['scenarios'])
    field = _check(output, 'field-'+name, 'pair', dict(changed, field=reference))
    assert field['field_status'] == 'not_evaluated' and 'field_snapshot' in field['missing']
    reason = {'snapshot': 'snapshot_mismatch', 'calibration': 'field_calibration',
              'views': 'independent_views', 'instance': 'instance_evidence', 'load': 'load_evidence'}
    assert reason[name] in field['missing']


def test_shifted_edge_high_return(output, trials):
    # A disputed S1 return beyond the pad enters the second footprint by
    # half a nanometre. Its native column has no corroborating OCC top.
    request = trials['pair']
    heights = request['heights']
    layer = next(l for l in heights.layers if l.x == 30 and l.y == 24)
    high = replace(layer, y=40, z_container=Z+.020, low_z_container=Z+.0195,
                   high_z_container=Z+.0205, raw_high_z_container=Z+.020)
    changed = replace(heights, layers=(*heights.layers, high))
    shifted = dict(request, heights=changed, scenarios=(Scenario(), Scenario(dy_m=5.e-10)))
    stale = _check(output, 'stale-layers', 'pair', shifted)
    assert stale['verdict'] == 'missing' and 'stale_layer_index' in stale['missing']
    updated = dict(shifted, index=propose_layers(request['snapshot'], changed))
    proof = _check(output, 'shifted-edge', 'pair', updated)
    assert proof['verdict'] == 'rejected' and 'interference' in proof['reasons']
    assert not proof['scenarios'][0]['interference_xy_container']
    assert proof['scenarios'][1]['interference_xy_container']


def test_conflict_and_missing_fixed_bottom(output, trials):
    request = trials['pair']
    heights = request['heights']
    layer = next(l for l in heights.layers if l.x == 30 and l.y == 24)
    conflict = replace(heights, layers=(*heights.layers, replace(layer, z_container=Z+.020,
        low_z_container=Z+.0195, high_z_container=Z+.0205, raw_high_z_container=Z+.020)))
    changed = dict(request, heights=conflict, index=propose_layers(request['snapshot'], conflict))
    proof = _check(output, 'conflict', 'pair', changed)
    assert 'height_conflict' in proof['missing'] and proof['support_ratio'] < .6
    unbound = _check(output, 'no-bottom', 'pair', dict(request, bottom_z_container=None))
    assert unbound['verdict'] == 'missing' and 'fixed_bottom_required' in unbound['missing']


@pytest.mark.parametrize('name', ['material_in_domain', 'closure_m', 'chain_verified'])
def test_unknown_body_property(output, trials, name):
    request = trials['pair']
    a, b = request['bodies']
    r = _check(output, name, 'pair', dict(request, bodies=(a, replace(b, **{name: None}))))
    assert r['verdict'] == 'missing' and 'unqualified_support' in r['missing']


def test_archived_field_missing(output):
    if 'ENTRY_OUT' not in os.environ and 'survey' not in os.environ:
        pytest.skip('R1948 archive requires the G7 offline environment')
    scan = survey_snapshot(Path(os.environ['survey']))
    index = propose_layers(scan)
    near = json.loads((Path(os.environ['CE'])/'near.json').read_bytes())
    wdh = sizes()['carryon']
    for direction, footprint in [('WDH-0', wdh[:2]), ('WHD-180', (wdh[0], wdh[2]))]:
        selected = near[direction]['selected']
        proof = _check(output, direction, 'R1948', dict(
            snapshot=scan, index=index, center_xy_container=tuple(x/1000 for x in selected['center_mm'][:2]),
            footprint=footprint, size_wdh=wdh,
            bottom_z_container=.530+selected['bottom_above_floor_mm']/1000))
        assert proof['layer_ids'] and proof['guaranteed_m2'] == 0
        assert proof['source_kind'] == 'field' and proof['field_status'] == 'not_evaluated'
        assert proof['verdict'] == 'missing'
        assert {'field_calibration', 'independent_views', 'instance_evidence',
                'load_evidence', 'height_evidence'} <= set(proof['missing'])
