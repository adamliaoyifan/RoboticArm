"""Synthetic boundary records only. No world, actuator or contact simulation."""

from copy import deepcopy

import numpy as np
import pytest

from research.newton_scene.carryon import SOLID_SHA, Instance, RigidState
from research.newton_scene.continuity import capture, verify_switch

TARGET = ('B', 7)


@pytest.fixture
def scene():
    bodies = [Instance(name, 7, SOLID_SHA) for name in 'ABC']
    tcp = RigidState(linear_m_s=np.array([.25, 0., 0.]), angular_rad_s=np.array([0., 0., 2.]))
    state = bodies[1].state
    state.position_m[0] = .125
    state.linear_m_s[:] = [.25, .25, 0.]
    state.angular_rad_s[2] = 2.
    return bodies, tcp


@pytest.mark.parametrize('event,old,new', [('attach', None, TARGET), ('release', TARGET, None),
                                            ('drop', TARGET, None), ('cancel_held', TARGET, TARGET)])
def test_switch(scene, event, old, new):
    bodies, tcp = scene
    before = capture(5, bodies, old)
    bodies[1].state.orientation_xyzw *= -1
    verify_switch(before, capture(5, reversed(bodies), new), TARGET, event, tcp)


@pytest.mark.parametrize('field', ['linear_m_s', 'angular_rad_s', 'position_m', 'orientation_xyzw'])
@pytest.mark.parametrize('index', range(3))
def test_reset_even_on_bystander(scene, index, field):
    bodies, tcp = scene
    before = capture(5, bodies, TARGET)
    getattr(bodies[index].state, field)[0] += .125
    with pytest.raises(ValueError, match='discontinuous|quaternion'):
        verify_switch(before, capture(5, bodies), TARGET, 'release', tcp)


@pytest.mark.parametrize('fault', ['velocity', 'generation', 'missing', 'alias', 'late',
                                  'duplicate', 'asset', 'nonfinite', 'stale', 'wrong owner'])
def test_reject_corruption(scene, fault):
    bodies, tcp = scene
    if fault == 'velocity':
        bodies[1].state.linear_m_s[:] = tcp.linear_m_s
    before = capture(5, bodies, TARGET)
    bodies = deepcopy(bodies)
    if fault == 'generation':
        bodies[0].generation += 1
    if fault == 'missing':
        bodies.pop()
    if fault == 'alias':
        bodies[0].state = bodies[1].state
    if fault == 'duplicate':
        bodies[0].instance_id = 'C'
    if fault == 'asset':
        bodies[0].asset_sha256 = 'other'
    if fault == 'nonfinite':
        bodies[2].state.position_m[1] = np.nan
    with pytest.raises(ValueError):
        after = capture(6 if fault == 'late' else 5, bodies, TARGET if fault == 'wrong owner' else None)
        verify_switch(before, after, ('B', 6) if fault == 'stale' else TARGET, 'release', tcp)
