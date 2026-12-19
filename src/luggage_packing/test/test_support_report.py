from types import SimpleNamespace as NS

import numpy as np
import pytest

from luggage_packing.support_report import SupportReporter

BOX = [[0, 0, .02], [.1, .1, .04]]


def bind(z):
    known = np.isfinite(z)
    state = np.where(known, 'occupied', 'unknown')
    surface = NS(source='raw', origin_xy_m=(0, 0), resolution_m=.01, state=state,
                 floor_z_container_m=0., ceiling_z_container_m=.06, surface_z_container=z)
    states = np.ones((6, 10, 10), np.uint8)
    states[0, ~known] = 0
    active = np.ones_like(states, bool)
    volume = NS(source='raw', resolution_m=.01, origin_container=(0, 0, 0),
                dimensions_xyz=(10, 10, 6), active=active.ravel(), states=states.tobytes())
    env = NS(source='raw', origin_xyz=(0, 0, 0), resolution_m=.01, ceiling_z=.06,
             states=states, active=active, blocked=states == 0, closed=states == 0)
    masks = [known] if known[0].all() else [known & (np.indices(z.shape)[1] < 4),
                                           known & (np.indices(z.shape)[1] >= 6)]
    extra = ~known & known[0].all()
    planes = [NS(source='raw', plane_id=i, band_mask=m, mask4=extra, mask8=extra,
                 conflict=extra, z_container_m=np.full_like(z, .019)) for i, m in enumerate(masks)]
    return SupportReporter(surface, volume, planes+planes, env)


@pytest.mark.parametrize('count', [0, 59, 60, 100])
def test_contact(count):
    z = np.full((10, 10), .01)
    z.flat[:count] = .02
    result = bind(z).report(BOX)
    assert result['near'] == pytest.approx(1.)
    assert result['native']['support_ratio'] == pytest.approx(count/100)
    assert (result['native']['reason'] is None) == (count >= 60)
    assert (result['native_geometry']['margin_m'] is None) == (count == 0)
    assert result['clearance']['release'] is None


def test_gap():
    z = np.full((10, 10), .02)
    z[4:6, 4:6] = np.nan
    reporter = bind(z)
    before = reporter.env.states.copy()
    result = reporter.report(BOX)
    p = result['planes'][0]
    assert (p['measured'], p['estimated'], p['inferred']) == pytest.approx((.96, 1., .04))
    assert result['native']['reason'] == 'unknown_above_floor'
    assert p['has_conflict'] and np.allclose(p['inferred_gap_m'], .001)
    assert np.array_equal(before, reporter.env.states)
    z[:, 4:6] = np.nan
    result = bind(z).report(BOX)
    assert result['native']['support_ratio'] == pytest.approx(.8)
    assert all(p['estimated'] == pytest.approx(.4) for p in result['planes'].values())
    assert [result['native_geometry'][a]['length_m'] for a in 'xy'] == pytest.approx([.02, .1])


@pytest.mark.parametrize('n', [4, 5, 8])
def test_edges(n):
    z = np.full((10, 10), .01)
    z[:, :n] = .02
    r = bind(z)
    assert r.report(BOX)['native_geometry']['margin_m'] == pytest.approx((n-5)*.01)
    assert r.report([[.005, 0, .02], [.095, .1, .04]])['native']['support_ratio'] == pytest.approx((n-.5)/9)
    z[0, 0] = .03
    assert bind(z).report(BOX)['native']['reason'] == 'edge_occupied_overlap'
    r.env.source = 'other'
    with pytest.raises(ValueError):
        r.report(BOX)
