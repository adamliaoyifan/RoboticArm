import numpy as np
import pytest

from luggage_packing.height_envelope import build_height_envelope
from luggage_packing.clearance_report import clearance_report, clear_windows


def build(states, cells=3, **options):
    active = states != 3
    kwargs = dict(source='E2', active=active, states=np.where(active, states, np.uint8(0)),
                  closed=active & (states != 1), origin_xyz=(0, 0, 0),
                  resolution_m=1, ceiling_z=12, box_height_m=cells)
    env = build_height_envelope(**(kwargs | options))
    assert not np.any(env.closed & ~env.blocked)
    assert not np.any(env.blocked & ~active)
    return env


def test_columns():
    v = np.zeros((12, 5, 7), 'u1')
    v[:, :, 0] = 1
    v[1:4, :, 2:4] = v[6:9, :, 2:4] = 1
    v[9, :, 3] = 1
    v[:, :, 4:] = 1
    v[11, :, 4] = 2
    v[6, :, 5] = 3
    v[8, :, 6] = 2
    env = build(v)
    assert env.lower[0].tolist() == [0, 0, 1, 6, 0, 0, 9]
    assert env.upper[0].tolist() == [12, 0, 4, 10, 0, 6, 12]
    assert not build(v, 4).has_clearance[0, 2]
    assert build(v, 4).digest != env.digest
    with pytest.raises(ValueError):
        env.lower.setflags(write=True)
    assert clear_windows(env, np.array([[2, 0, 1, 1, 5], [2, 0, 1, 2, 5]]),
                         source='E2').tolist() == [True, False]


@pytest.mark.parametrize('height,n', [(0.2, 20), (0.2001, 21), (0.21, 21), (0.2101, 22)])
def test_height(height, n):
    env = build(np.ones((12, 5, 7), 'u1'), height, resolution_m=.01, ceiling_z=.117)
    assert env.required_cells == n
    assert env.z_m(12) == .117


@pytest.mark.parametrize('level,count', [(2, 0), (3, 1), (5, 1), (6, 0)])
def test_intersections(level, count):
    v = np.ones((12, 5, 7), 'u1')
    v[level, 0, 0] = 0
    r = clearance_report(build(v), ((0, 0, 3), (1, 1, 6)), source='E2')
    assert r.nominal.unknown_inside == count and r.release is None
    assert r.nominal.unknown_below == int(level == 2)
    assert r.nominal.blocked_above == int(level == 6)


def test_contact_and_release():
    v = np.ones((12, 5, 7), 'u1')
    v[3, 0, 1] = 0
    env = build(v)
    r = clearance_report(env, ((0, 0, 3), (1, 1, 6)), ((-.1, 0, 3), (1, 1, 6)), source='E2')
    assert r.nominal.simplified_clear and r.release.out_of_bounds and not r.release.native_clear
    assert not clearance_report(env, ((0, 0, 3), (1.5, 1, 6)), source='E2').nominal.native_clear


@pytest.mark.parametrize('options', [dict(version=2), dict(source=''), dict(box_height_m=0),
                                     dict(box_height_m=np.nan), dict(closed=np.zeros(3, bool))])
def test_reject(options):
    with pytest.raises(ValueError):
        build(np.ones((12, 5, 7), 'u1'), **options)
