"""Measured contact covers only the native upper faces at the proposed bottom."""
import json
from pathlib import Path
import subprocess

import pytest
from ament_index_python.packages import get_package_prefix
from luggage_packing.placement_solver import _default_params
from test_cpp_geometry_controls import BOX_DIRECTION, PATCH_DIRECTION, box, scene


def query(fraction, other_height, *, minimum=None, blocked=False):
    geometry = scene()
    geometry['hull']['upper'] = [.4, .3, 2.]
    geometry['min_support_ratio'] = _default_params()['min_support_ratio'] if minimum is None else minimum
    patch = geometry['supports'][0]
    patch.update(lower=[0., 0., .81], upper=[.4*fraction, .3, .81], z_container=.81,
                 authority=geometry['identity'], measured_direction=dict(PATCH_DIRECTION))
    if other_height is not None:
        geometry['supports'].append(dict(patch, lower=[.4*fraction, 0., other_height],
                                         upper=[.4, .3, other_height], z_container=other_height))
    if blocked:
        geometry['blocked'] = [dict(lower=[.35, .2, .82], upper=[.36, .25, .84])]
    request = dict(operation='placements', scene=geometry,
                   box=box(bearing_direction=dict(BOX_DIRECTION)))
    return call(request)


def call(request):
    cli = Path(get_package_prefix('luggage_decision_core'))/'lib/luggage_decision_core/decision_core_cli'
    result = subprocess.run([cli], input=json.dumps(request)+'\n', text=True,
                            capture_output=True, check=True, timeout=10)
    return json.loads(result.stdout.splitlines()[-1])


@pytest.mark.parametrize('fraction', [.6, .9625])
def test_known_lower_cells_are_not_counted_as_contact(fraction):
    candidates = query(fraction, .79)['placements']
    assert candidates
    for candidate in candidates:
        assert candidate['support_ratio'] == pytest.approx(fraction)
        assert candidate['lower'][2] == pytest.approx(.81)


@pytest.mark.parametrize('fraction,height', [(.599, .79), (.96, None), (.96, .83)])
def test_insufficient_unknown_or_penetrating_rejected(fraction, height):
    assert not query(fraction, height)['placements']


def test_volume_blocker_is_independent_of_contact():
    assert not query(.96, .79, blocked=True)['placements']


@pytest.mark.parametrize('minimum', [.5, 1.01, '0.6'])
def test_reject_invalid_contact_policy(minimum):
    assert query(.96, .79, minimum=minimum)['status'] == 'INPUT_INVALID'


def test_reachable_interior_contact_proposals_are_symmetric_and_require_measurement():
    request = dict(operation='contact_proposals',
                   domain=dict(cell_size_m=.005, shape=[100, 64], origin_uv_top_m=[-.25, -.16]))
    result = call(request)
    assert result['permission'] == 'PROPOSAL_ONLY_REQUIRES_OBSERVED_QUALITY'
    assert not result['execution_authority']
    offsets = {round(q['center_uv_top_m'][0], 6) for q in result['queries']
               if abs(q['center_uv_top_m'][1]) < 1e-9}
    assert {0., .125, -.125}.issubset(offsets)
    assert any(0. < u < .125 and -u in offsets for u in offsets)


def test_region_quota_preserves_full_contact_over_earlier_partial_edges():
    geometry = scene()
    geometry['hull']['upper'] = [1., .3, 2.]
    geometry['min_support_ratio'] = _default_params()['min_support_ratio']
    top = geometry['supports'][0]
    geometry['supports'] = [dict(top, lower=[.84, 0., .79], upper=[1., .3, .79], z_container=.79,
                                 measured_direction=dict(PATCH_DIRECTION))]
    # The .79 sliver no longer halves the quota. Keep enough full contacts
    # to saturate all 16 slots, with partial edges on the deep side first.
    for i in range(42):
        geometry['supports'].append(dict(top, lower=[i*.02, 0., .81],
                                         upper=[(i+1)*.02, .3, .81], z_container=.81,
                                         measured_direction=dict(PATCH_DIRECTION)))
    candidates = call(dict(operation='placements', scene=geometry,
                           box=box(bearing_direction=dict(BOX_DIRECTION))))['placements']
    assert candidates and all(p['support_ratio'] == pytest.approx(1.) for p in candidates)


@pytest.mark.parametrize('transpose', [False, True])
def test_inset_top_has_symmetric_measurable_contacts(transpose):
    import numpy as np
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.suction_contact_model import load_suction_contact_model
    from luggage_perception.suction_footprint_containment import check_convex_footprint_containment

    config = Path(get_package_share_directory('luggage_description'))/'config/suction_contact_model.yaml'
    model = load_suction_contact_model(config)
    half = np.array(model.footprint_size_xy_m)/2 + model.boundary_margin_m
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half
    # Carryon outer grid rounds up by one cell. Only the inset flat face seals.
    support = np.zeros((111, 81), dtype=bool)
    support[12:101, 6:72] = True
    origin = np.array([-.275, -.2])
    if transpose:
        support, origin = support.T, origin[::-1]
    domain = dict(shape=support.shape, origin_uv_top_m=origin.tolist(), cell_size_m=.005)
    queries = call(dict(operation='contact_proposals', domain=domain))['queries']
    assert len(queries) <= 48

    def contained(uv):
        return check_convex_footprint_containment(
            support, origin_uv=origin, cell_size_m=.005, vertices_uv=uv + corners).contained

    center = origin + np.array(support.shape)*.005/2
    for axis in np.eye(2):
        # The old inner probes cross the supported boundary even on the long axis.
        for sign in (-1, 1):
            assert not contained(center + sign*.225*axis*support.shape*.005)

    accepted = set()
    for query in queries:
        uv = np.array(query['center_uv_top_m'])
        if contained(uv):
            offset = np.round(uv - center, 7)
            u, v = offset[::-1] if transpose else offset
            accepted.add((u, v, query['yaw_rad']))
    for yaw in np.arange(4)*np.pi/2:
        assert (0., 0., yaw) in accepted
        assert any(u >= .08 and v == 0 and y == yaw and (-u, v, y) in accepted
                   for u, v, y in accepted)
        assert any(v >= .04 and u == 0 and y == yaw and (u, -v, y) in accepted
                   for u, v, y in accepted)
