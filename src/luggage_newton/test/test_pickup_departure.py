from itertools import product
import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
from luggage_newton import vacuum
from luggage_newton.pickup_departure import PickupDeparture
from luggage_newton.vacuum import Vacuum


def frame(z, x=0., tilt=0.):
    value = np.eye(4)
    value[:3, 3] = [x, 0., z]
    value[:3, :3] = Rotation.from_rotvec([0., tilt, 0.]).as_matrix()
    return value


def pose(z):
    return [0., 0., z, 0., 0., 0., 1.]


@pytest.fixture
def guard():
    cargo = np.array(list(product((-.2, .2), (-.1, .1), (0., .2))))
    deck = np.array(list(product((-.5, .5), (-.5, .5), (-.8, 0.))))
    return PickupDeparture(cargo, deck)


@pytest.mark.parametrize('dynamic', [False, True])
def test_only_uncapped_vacuum_loads_the_physical_support(guard, tmp_path, monkeypatch, dynamic):
    scene = SimpleNamespace(container=np.eye(4), base=np.eye(4))
    session = SimpleNamespace(identity=dict(epoch=17))
    hello = dict(arrival=dict(model_name='carryon_17_1', generation=1))
    if dynamic:
        hello['until_saturation'] = True
    load = Mock(return_value=guard)
    monkeypatch.setattr(PickupDeparture, 'load', load)
    monkeypatch.setattr(vacuum.ContactSurface, 'load', lambda *args: SimpleNamespace(points=guard.vertices))
    monkeypatch.setattr(vacuum, 'model_inputs', lambda assets: ())
    monkeypatch.setattr(vacuum, 'surfaces', lambda: [('carryon', guard.vertices)])
    monkeypatch.setattr(vacuum, 'MeshDistances', Mock())
    actuator = Vacuum(Mock(), session, None, tmp_path, scene, None, 10, hello)
    actuator.log.close()
    if dynamic:
        load.assert_called_once_with(tmp_path, hello, guard.vertices)
        assert actuator.departure is guard
    else:
        load.assert_not_called()
        assert actuator.departure is None


def test_initial_contact_uses_the_inclusive_penetration_limit(guard):
    guard.start(pose(-PENETRATION_TOLERANCE_M), 1)
    guard.observe(frame(-PENETRATION_TOLERANCE_M), 2)
    with pytest.raises(ValueError, match='PLATFORM_INITIAL'):
        guard.start(pose(np.nextafter(-PENETRATION_TOLERANCE_M, -np.inf)), 3)


def test_rocking_cannot_lower_a_different_corner_during_lift(guard):
    guard.start(pose(-.0008), 1)
    guard.observe(frame(-.0004, tilt=.001), 2)
    with pytest.raises(ValueError, match='PLATFORM_DEPARTURE'):
        guard.observe(frame(-.0004, tilt=-.001), 3)


def test_roundoff_may_not_accumulate_below_the_attachment(guard):
    guard.start(pose(0.), 1)
    guard.observe(frame(-guard.epsilon), 2)
    with pytest.raises(ValueError, match='PLATFORM_DEPARTURE'):
        guard.observe(frame(-2*guard.epsilon), 3)


def test_must_lift_before_leaving_the_deck(guard):
    guard.start(pose(0.), 1)
    with pytest.raises(ValueError, match='PLATFORM_DEPARTURE'):
        guard.observe(frame(0., x=.4), 2)


def test_transport_uses_finite_platform_including_edges_and_interior(guard):
    guard.start(pose(0.), 1)
    guard.observe(frame(.01), 2)
    guard.observe(frame(-.2, x=2.), 3)
    guard.observe(frame(-.2, x=.701), 4)
    with pytest.raises(ValueError, match='PLATFORM_REENTRY'):
        guard.observe(frame(-.2, x=.7), 5)
    with pytest.raises(ValueError, match='PLATFORM_REENTRY'):
        guard.observe(frame(-.4), 6)


@pytest.mark.parametrize('ms', [5, 10])
@pytest.mark.parametrize('return_gap', [1e-7, 0., -1e-8, -.01])
def test_initial_touch_then_reentry_keeps_the_rejected_sample(guard, ms, return_gap, tmp_path):
    actuator = Vacuum.__new__(Vacuum)
    actuator.output = tmp_path
    actuator.arrival = SimpleNamespace(model_name='A', generation=1)
    actuator.hold = object()
    actuator.mask = 'held'
    actuator.scene = SimpleNamespace(container=np.eye(4))
    hit = dict(pair=['carryon', 'uld'], gap_m=.1, points=[[0., 0., 1.]] * 2)
    actuator.fixed = SimpleNamespace(closest=lambda poses: hit)
    actuator.departure = guard
    guard.start(pose(-7.8e-8), 1)

    def observe(seq, z):
        row = dict(seq=seq, sim_ns=seq*ms*1_000_000, phase='HELD', arrival=vars(actuator.arrival),
                   pose=pose(z), twist=[0.] * 6)
        actuator.pending = row['pose'], row['twist']
        actuator.observe(row)

    observe(2, -7.81e-8)
    observe(3, 5.2e-8)
    observe(4, guard.epsilon)
    assert not guard.departed
    assert not actuator.detach({})[0]
    observe(5, np.nextafter(guard.epsilon, np.inf))
    assert guard.departed
    with pytest.raises(ValueError, match='PLATFORM_REENTRY:6'):
        observe(6, return_gap)
    assert actuator.state['seq'] == 5
    rejected = json.loads((tmp_path/'collision.json').read_text())
    assert rejected['seq'] == 6 and rejected['payload_clearance'] == hit
