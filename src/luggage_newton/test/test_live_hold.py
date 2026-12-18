from copy import deepcopy

import numpy as np
import pytest

from luggage_newton.vacuum import RigidHold, RigidState, check_switch, Vacuum


def test_held_solver_velocity_and_release():
    tcp = RigidState(np.array([.34, .03, .81]), np.array([1.,0.,0.,0.]),
                     np.array([.01,.03,.02]), np.array([.3,-.2,.5]))
    pose = [.36,.05,.69,0.,0.,0.,1.]
    hold = RigidHold(tcp, pose)
    tcp.position_m[0] += .35
    p, v = hold.sample(tcp)
    assert p[0] == np.float32(.71)
    arrival = dict(model_name="A", generation=1)
    prior = dict(pose=p, twist=v, held=True)
    row = dict(seq=35, pose=p, twist=v, arrival=arrival, phase="HELD")
    receipt = dict(seq=35, operation="release", arrival=arrival, prior=prior, before=prior,
                   after=dict(prior, held=False))
    check_switch(row, tcp, receipt)
    for change in (dict(held=True), dict(twist=[0.]*6), dict(pose=pose)):
        with pytest.raises(ValueError):
            check_switch(row, tcp, dict(receipt, after=dict(prior, held=False) | change))
    with pytest.raises(ValueError):
        check_switch(row, tcp, dict(receipt, arrival=dict(arrival, generation=2)))
    corrupt = deepcopy(receipt)
    corrupt["after"]["twist"] = [0.]*6
    with pytest.raises(ValueError):
        check_switch(row, tcp, corrupt)


def test_brake_latches_across_controller_ticks():
    actuator = Vacuum.__new__(Vacuum)
    actuator.brake = [.3]*6
    assert actuator.interlock([.5]*6) == actuator.brake
    assert actuator.interlock(None) is None


def test_held_collision_retains_rejected_sample(tmp_path):
    import json
    from types import SimpleNamespace

    actuator = Vacuum.__new__(Vacuum)
    actuator.output = tmp_path
    actuator.arrival = SimpleNamespace(model_name='A', generation=1)
    actuator.hold = object()
    actuator.mask = 'held'
    actuator.scene = SimpleNamespace(container=np.eye(4))
    hit = dict(pair=['carryon', 'uld'], gap_m=0., points=[[0., 0., 1.]] * 2)
    actuator.fixed = SimpleNamespace(closest=lambda poses: hit)
    row = dict(seq=42, sim_ns=210000000, phase='HELD', arrival=vars(actuator.arrival),
               pose=[0., 0., 1., 0., 0., 0., 1.], twist=[0.] * 6)
    actuator.pending = row['pose'], row['twist']
    actuator.state = dict(seq=41)
    with pytest.raises(ValueError, match='held payload collision'):
        actuator.observe(row)
    assert actuator.state == dict(seq=41)
    rejected = json.loads((tmp_path / 'collision.json').read_text())
    assert rejected['seq'] == 42 and rejected['mask'] == 'held'
    assert rejected['payload_clearance'] == hit


@pytest.mark.parametrize('gap,plate,dq,contacts,gate,accepted', [
    (8.975038747186015e-7, .003, 0., 23, True, True),  # C2, step 8238
    (.0001, .003, 0., 1, True, True),
    (np.nextafter(.0001, np.inf), .003, 0., 1, True, False),
    (-.003, .003, 0., 1, True, False),
    (-.0029, .003, 0., 1, True, True),
    (float('nan'), .003, 0., 1, True, False),
    (0., 0., 0., 1, True, False),
    (0., .003, .001, 1, True, False),
    (0., .003, 0., 0, True, False),
    (0., .003, 0., 1, False, False),
])
def test_suction_contact_band_preserves_pose_and_other_gates(gap, plate, dq, contacts, gate, accepted):
    from types import SimpleNamespace
    tcp = RigidState(np.array([0., 0., .25]), np.array([1., 0., 0., 0.]), np.zeros(3), np.zeros(3))
    pose = [0., 0., .125, 0., 0., 0., 1.]
    actuator = Vacuum.__new__(Vacuum)
    actuator.arrival = SimpleNamespace(model_name='A')
    actuator.state = dict(phase='PICKUP', pose=pose.copy(), twist=[0.]*6, dq=[dq]*6, contacts=contacts)
    actuator.base = np.eye(4)
    actuator.tcp = lambda _: tcp
    actuator.gate = SimpleNamespace(evaluate=lambda *args: SimpleNamespace(
        ok=gate, reason='test', retention_margin=7.))
    actuator.event = {}
    actuator.surface = SimpleNamespace(gaps=lambda *args: (gap, plate))
    actuator.planning_scene = actuator.pickup = None
    actuator.measurement = SimpleNamespace()
    switches = []
    actuator.switch = lambda op, **kwargs: switches.append(op)
    ok, _ = actuator.attach(dict(model_name='A'))
    assert ok is accepted
    assert actuator.event['suction_gap_tolerance_m'] == .0001
    assert switches == (['attach'] if accepted else [])
    if accepted:
        assert actuator.hold.sample(tcp)[0] == pose
