from dataclasses import replace
import math

import pytest

from g10_planes.elevation.support.cases import prepare
from g10_planes.elevation.support.fixtures import controlled_request
from g10_planes.elevation.support.reference import CASES, compare, reference
from g10_planes.integration.support.workload import sizes
from luggage_packing.held_support import Cell, Scenario, evaluate_support


@pytest.mark.parametrize('name', CASES)
def test_frozen_controls(name):
    _, request = prepare(name)
    result = evaluate_support(**request)
    assert compare(reference(name), result) is None, (name, result)
    if name == 'hole':
        assert len(result['scenarios'][0]['holes_xy_container']) == 1


def fixture(split=False):
    return controlled_request((0., 0.), (.55, .40), .30, split=split)


def set_body(request, **changes):
    snapshot = request['snapshot']
    bodies = (replace(snapshot.supports[0], **changes), *snapshot.supports[1:])
    request['snapshot'] = replace(snapshot, supports=bodies)


def set_cells(request, cells):
    request['snapshot'] = replace(request['snapshot'], cells=tuple(cells))


@pytest.mark.parametrize('size', sizes().values())
def test_oriented_dimensions(size):
    w, d, h = size
    for footprint in ((w, d), (d, w), (w, h), (h, w)):
        request = controlled_request((.15, -.11), footprint, 0., size_wdh=size)
        result = evaluate_support(**request)
        assert result['verdict'] == 'proved'
        assert result['support_ratio'] == pytest.approx(1.)


@pytest.mark.parametrize('shape', ['tilt', 'step', 'wheels'])
def test_nonplanar(shape):
    request = fixture()
    cells = []
    for i, c in enumerate(request['snapshot'].cells):
        ix, iy = divmod(i, 10)
        shift = {'tilt': .002*ix, 'step': .02*(ix > 4),
                 'wheels': .02*(ix in (0, 9) and iy in (0, 9))}[shape]
        cells.append(replace(c, low_z_container=c.low_z_container+shift,
                             high_z_container=c.high_z_container+shift))
    set_cells(request, cells)
    request['bottom_z_container'] = None
    result = evaluate_support(**request)
    assert result['verdict'] == 'rejected'
    assert result['support_ratio'] < .6


@pytest.mark.parametrize('changes,reason', [
    ({'chain_verified': False}, 'unqualified_support:left'),
    ({'material_in_domain': False}, 'unqualified_support:left'),
    ({'qualified_weight_n': (100., 110.)}, 'unqualified_support:left'),
    ({'static_friction': .05}, 'slip:left'),
    ({'stiffness_pa_per_m': 1000.}, 'settlement:left'),
    ({'min_reaction_n': 50.}, 'insufficient_reaction:left'),
])
def test_lower_body(changes, reason):
    request = fixture(split=True)
    set_body(request, **changes)
    result = evaluate_support(**request)
    assert reason in result['reasons']
    assert result['verdict'] != 'proved'


def test_dual_range_and_transfer():
    request = fixture(split=True)
    request['load'] = replace(request['load'], weight_n=(75., 85.),
                              com_offsets_m=(-.012, -.008, .012, .008))
    result = evaluate_support(**request)
    assert result['verdict'] == 'proved'
    values = result['scenarios'][0]
    assert values['seam_m'] == pytest.approx(.11)
    assert values['stability_margin_m'] == pytest.approx(.192)
    assert values['transfer_n'] > 0
    # Exact integral of x² over the symmetric x strips gives the roll response.
    a, b = .055, .22
    k = 3*(b*b-a*a)/(4*(b**3-a**3))
    expected = (75*(.5-.012*k), 85*(.5+.012*k))
    for side in ('left', 'right'):
        assert values['reactions_n'][side] == pytest.approx(expected)
    request['load'] = replace(request['load'], max_transfer_n=.1,
                              max_bending_nm=.1, max_differential_m=1.e-7,
                              max_seam_m=.09)
    result = evaluate_support(**request)
    assert {'seam', 'bending', 'transfer', 'differential_settlement'} <= set(result['reasons'])


def test_optional_or_unknown_force_is_never_silently_dropped():
    request = fixture()
    first, *others = request['snapshot'].cells
    set_cells(request, [replace(first, low_z_container=.293, high_z_container=.3), *others])
    assert 'ambiguous_contact:single' in evaluate_support(**request)['reasons']
    set_cells(request, others)
    result = evaluate_support(**request)
    assert result['verdict'] == 'missing'
    assert result['scenarios'][0]['missing_xy_container'] == [first.bounds_xy_container]
    set_cells(request, [*others, first, first])
    assert 'ambiguous_overlap' in evaluate_support(**request)['reasons']


def test_fixed_height_and_correlated_common_interval():
    request = fixture()
    request.update(bottom_z_container=None,
                   scenarios=(Scenario(common_z_m=.0004, down_m=.0002),
                              Scenario(common_z_m=-.0004, up_m=.0002)))
    result = evaluate_support(**request)
    assert result['verdict'] == 'proved'
    assert result['contact_interval_z_container'] == pytest.approx((.2997, .3003))
    request['bottom_z_container'] = .2996
    assert 'interference' in evaluate_support(**request)['reasons']
    request.update(bottom_z_container=None,
                   scenarios=(Scenario(common_z_m=.003), Scenario(common_z_m=-.003)))
    result = evaluate_support(**request)
    assert result['verdict'] == 'rejected'
    assert 'empty_height_interval' in result['reasons']
    assert result['contact_interval_z_container'] is None


def test_partial_overlap_and_pose_uncertainty():
    request = fixture()
    # Supporting area is exactly 60% at nominal x, despite 2 of 3 rectangles.
    set_cells(request, (Cell((-.30, -.22, -.165, .22), 'hole'),
                        Cell((-.165, -.22, .165, .22), 'surface', .30, .30, 'single'),
                        Cell((.165, -.22, .30, .22), 'hole')))
    assert evaluate_support(**request)['support_ratio'] == pytest.approx(.60)
    request['scenarios'] = (Scenario(), Scenario(dx_m=.03))
    assert 'uncovered_footprint' in evaluate_support(**request)['reasons']


def test_incompressible_protrusion():
    request = fixture()
    first, *others = request['snapshot'].cells
    set_cells(request, [Cell(first.bounds_xy_container, 'obstacle', .3002, .3002), *others])
    assert 'interference' in evaluate_support(**request)['reasons']


def test_field_and_unbounded_inputs():
    request = fixture()
    snapshot = request['snapshot']
    request['snapshot'] = replace(snapshot, controlled=False)
    assert evaluate_support(**request)['reasons'] == ['unqualified_source']
    request['snapshot'] = snapshot
    for missing in (None, replace(request['load'], com_offsets_m=None),
                    replace(request['load'], weight_n=(1., math.inf))):
        request['load'] = missing
        assert evaluate_support(**request)['verdict'] == 'missing'


def test_partial_thermal_readings(monkeypatch):
    from g10_planes.elevation.support import verify

    class Sensor:
        def __init__(self, value):
            self.value = value

        def read_bytes(self):
            return self.value

    sensors = [Sensor(None), Sensor(b'52000\n')]
    monkeypatch.setattr(verify.Path, 'glob', lambda self, pattern: sensors)
    assert list(verify.hardware().values()) == [None, '52000']
