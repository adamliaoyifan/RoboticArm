"""Sequential multi-box lifecycle units: capacity, entity switches, rebinding."""
from contextlib import contextmanager
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_newton.entity import Arrival, Cargo, Phase
from luggage_newton.sensors import advance_arrival
from luggage_newton.session import Session


EPOCH = 5150
DT_NS = 10000000


def _cycle(cargo, arrival):
    cargo.sync(arrival, _measurement())
    cargo.attach(arrival)
    cargo.release(arrival)
    cargo.finalize(arrival)


def test_cargo_capacity_bounds_the_sequence():
    cargo = Cargo(EPOCH, capacity=2)
    first = cargo.spawn()
    _cycle(cargo, first)
    assert cargo.placed == (first,) and cargo.phase is Phase.EMPTY
    second = cargo.spawn()
    assert second == Arrival(f"carryon_{EPOCH}_3", 3)
    _cycle(cargo, second)
    with pytest.raises(ValueError, match="world capacity"):
        cargo.spawn()


def test_default_capacity_is_unchanged():
    cargo = Cargo(EPOCH)
    arrivals = [cargo.spawn()]
    _cycle(cargo, arrivals[0])
    for _ in range(2):
        arrivals.append(cargo.spawn())
        _cycle(cargo, arrivals[-1])
    assert len(arrivals) == 3
    with pytest.raises(ValueError, match="world capacity"):
        cargo.spawn()


def _measurement():
    from luggage_newton.entity import Measurement
    return Measurement(.55, .4, .25, 1, True, 1.0)


class StubArray(np.ndarray):
    """Warp-array stand-in: numpy() reads back, assign() overwrites rows."""

    def numpy(self):
        return self

    def assign(self, value):
        np.copyto(self, np.asarray(value, dtype=self.dtype))


def _stub(rows, width):
    return np.zeros((rows, width), dtype=np.float32).view(StubArray)


class StubBody:
    """Rows track the staged bodies; solver writes land on current buffers."""

    def __init__(self, bodies):
        self.body_q = _stub(bodies, 7)
        self.body_qd = _stub(bodies, 6)


class StubStepper:
    def __init__(self, bodies, pose):
        self.current = StubBody(bodies)
        self.after = StubBody(bodies)
        self.current.body_q[0] = np.asarray(pose, dtype=np.float32)
        self.pose = SimpleNamespace(numpy=lambda: self.current.body_q)
        self.twist = SimpleNamespace(numpy=lambda: self.current.body_qd)
        self.forward = SimpleNamespace(detect="graph")
        self.count = 0

    def checked_count(self):
        return self.count

    def advance(self):
        self.current, self.after = self.after, self.current
        return 0


@pytest.fixture
def constraint(monkeypatch):
    events = []
    recording = None

    @contextmanager
    def capture():
        nonlocal recording
        recording = SimpleNamespace(graph=[])
        yield recording
        recording = None

    def launch(graph, stream=None):
        events.append(graph)

    def copy(dest, src, **kwargs):
        np.copyto(dest.numpy(), src.numpy())

    warp = SimpleNamespace(copy=copy, capture_launch=launch, synchronize_stream=lambda: None,
                           ScopedCapture=capture)
    monkeypatch.setitem(sys.modules, "warp", warp)
    path = Path(__file__).resolve().parents[3] / "research/packing_newton/devices/attachment.py"
    spec = spec_from_file_location("attachment", path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, events


RELEASE_POSE = [-2.66, -.04, .98, 0., 0., 0., 1.]


def _constraint(module, bodies=2):
    stepper = StubStepper(bodies, RELEASE_POSE)
    session = Session("carryon-A", EPOCH, DT_NS)
    session.seq = 10
    return module.Constraint(stepper, session, bodies), stepper, session


def _entity(session, constraint, operation, arrival=None, bodies=None):
    cargo = constraint.cargo
    if bodies is None:
        bodies = [vars(a) for a in cargo.bodies]
    return dict(session.packet("entity", session.seq), operation=operation,
                arrival=vars(arrival) if isinstance(arrival, Arrival) else arrival,
                bodies=bodies)


def _prepare(constraint):
    """Drive the first arrival to RELEASED, ready for finalize."""
    arrival = constraint.arrival
    constraint.cargo.sync(arrival, _measurement())
    constraint.cargo.attach(arrival)
    constraint.cargo.release(arrival)


def test_first_arrival_is_prespawned_at_the_release_pose(constraint):
    module, _ = constraint
    subject, stepper, session = _constraint(module, bodies=1)
    assert subject.arrival == Arrival(f"carryon_{EPOCH}_1", 1)
    assert subject.cargo.phase is Phase.PICKUP
    assert stepper.current.body_q[0].tolist() == np.asarray(RELEASE_POSE, dtype=np.float32).tolist()


def test_only_spawn_advances_to_the_next_staged_body(constraint):
    module, events = constraint
    subject, stepper, session = _constraint(module, bodies=2)
    _prepare(subject)
    request = _entity(session, subject, "finalize", subject.arrival)
    receipt = subject.entity(session, request)
    session.check(receipt, "entity_ack", session.seq)
    assert receipt["operation"] == "finalize" and subject.cargo.phase is Phase.EMPTY
    assert subject.index == 0 and subject.physical_phase is Phase.RELEASED
    spawned = Arrival(f"carryon_{EPOCH}_3", 3)
    request = _entity(session, subject, "spawn", spawned,
                      bodies=[vars(a) for a in subject.cargo.bodies] + [vars(spawned)])
    receipt = subject.entity(session, request)
    assert receipt["arrival"] == vars(spawned)
    assert subject.cargo.current == spawned
    assert subject.arrival == spawned
    assert subject.index == 1
    assert stepper.current.body_q[1].tolist() == np.asarray(RELEASE_POSE, dtype=np.float32).tolist()
    assert np.all(stepper.current.body_qd == 0.)


def test_entity_refuses_wrong_bodies_operations_and_held(constraint):
    module, _ = constraint
    subject, stepper, session = _constraint(module, bodies=2)
    _prepare(subject)
    with pytest.raises(ValueError, match="pickup occupied"):
        subject.entity(session, _entity(session, subject, "spawn", subject.arrival))
    with pytest.raises(ValueError, match="unknown finalize identity"):
        subject.entity(session, _entity(session, subject, "finalize",
                                        Arrival("carryon_x", 9)))
    request = _entity(session, subject, "finalize", subject.arrival)
    request["bodies"] = []
    with pytest.raises(ValueError, match="invalid physical ownership"):
        subject.entity(session, request)
    subject.entity(session, _entity(session, subject, "finalize", subject.arrival))
    with pytest.raises(ValueError, match="unknown spawn identity"):
        subject.entity(session, _entity(session, subject, "spawn",
                                        Arrival(f"carryon_{EPOCH}_5", 5),
                                        bodies=[vars(a) for a in subject.cargo.bodies]
                                        + [dict(model_name=f"carryon_{EPOCH}_5", generation=5)]))


def test_switch_attaches_the_current_body_row_only(constraint):
    module, _ = constraint
    subject, stepper, session = _constraint(module, bodies=2)
    request = dict(session.packet("switch", session.seq), arrival=vars(subject.arrival),
                   operation="attach",
                   measurement=dict(width=.55, depth=.4, height=.25, height_source=1,
                                    yaw_valid=True, stamp_sec=1.0),
                   twist=[.1, .2, .3, .4, .5, .6])
    receipt = subject.switch(session, request)
    assert receipt["after"]["held"] is True
    assert stepper.current.body_qd[0].tolist() == np.float32([.1, .2, .3, .4, .5, .6]).tolist()
    assert np.all(stepper.current.body_qd[1:] == 0.)


def test_park_pins_the_unspawned_rows_to_their_scene_poses(constraint):
    module, _ = constraint
    subject, stepper, session = _constraint(module, bodies=2)
    subject.poses = np.asarray([[0., 0., -50., 0., 0., 0., 1.],
                                [0., 0., -50.5, 0., 0., 0., 1.]], dtype=np.float32)
    stepper.pose.numpy()[1] = [9.] * 7
    stepper.twist.numpy()[1] = [3.] * 6
    subject.park()
    assert stepper.pose.numpy()[1].tolist() == np.asarray(
        [0., 0., -50.5, 0., 0., 0., 1.], dtype=np.float32).tolist()
    assert np.all(stepper.twist.numpy()[1] == 0.)
    assert stepper.current.body_q[1].tolist() == stepper.pose.numpy()[1].tolist()
    assert stepper.current.body_qd[1].tolist() == stepper.twist.numpy()[1].tolist()


def test_park_is_inert_for_the_single_body_scene(constraint):
    module, _ = constraint
    subject, stepper, session = _constraint(module, bodies=1)
    stepper.pose.numpy()[0] = [7.] * 7
    subject.park()
    assert stepper.current.body_q[0].tolist() == np.asarray([7.] * 7, dtype=np.float32).tolist()


def test_held_sample_writes_only_the_current_row(constraint):
    module, _ = constraint
    subject, stepper, session = _constraint(module, bodies=2)
    request = dict(session.packet("switch", session.seq), arrival=vars(subject.arrival),
                   operation="attach",
                   measurement=dict(width=.55, depth=.4, height=.25, height_source=1,
                                    yaw_valid=True, stamp_sec=1.0),
                   twist=[0.] * 6)
    subject.switch(session, request)
    channels = _FakeChannel()
    sample = dict(session.packet("rigid", session.seq + 1),
                  arrival=vars(subject.arrival),
                  pose=[1., 2., 3., 0., 0., 0., 1.], twist=[.5] * 6)
    channels.push(sample)
    joints = {"base_fk": {"suction_contact_frame": [[0.] * 3, [0.] * 3, [0.] * 3, [0.] * 3]},
              "tcp_velocity": [0.] * 6}
    count = subject.advance(channels, session, joints)
    assert count == 0 and stepper.current.body_q[0][0] == np.float32(1.)
    assert stepper.current.body_q[1].sum() == 0.


class _FakeChannel:
    def __init__(self):
        self.queue = []

    def push(self, packet):
        self.queue.append(packet)

    def send(self, data):
        return len(data)

    def recvmsg(self, size):
        import json
        return json.dumps(self.queue.pop(0)).encode(), None, 0, None

    def settimeout(self, value):
        pass


def test_sensor_arrival_tracks_the_sequence_and_refuses_the_rest():
    current = Arrival(f"carryon_{EPOCH}_1", 1)
    nxt = dict(arrival=dict(model_name=f"carryon_{EPOCH}_3", generation=3))
    assert advance_arrival(current, nxt) == Arrival(f"carryon_{EPOCH}_3", 3)
    forward = dict(arrival=dict(model_name=f"carryon_{EPOCH}_5", generation=5))
    assert advance_arrival(Arrival(f"carryon_{EPOCH}_3", 3), forward) == Arrival(
        f"carryon_{EPOCH}_5", 5)
    for arrival in (dict(model_name=f"carryon_{EPOCH + 1}_7", generation=7),
                    dict(model_name=f"carryon_{EPOCH}_3", generation=2)):
        with pytest.raises(ValueError, match="stale sensor arrival"):
            advance_arrival(Arrival(f"carryon_{EPOCH}_3", 3), dict(arrival=arrival))


def test_vacuum_placed_clearance_tracks_the_closest_placed_body():
    from luggage_newton.vacuum import Vacuum
    actuator = Vacuum.__new__(Vacuum)
    actuator.pickup = SimpleNamespace(cargo=SimpleNamespace(placed=(object(),)))
    frames = {}
    actuator.placed = SimpleNamespace(closest=lambda poses: frames.setdefault(
        tuple(sorted(poses)), dict(gap_m=.25 if 0 in poses["first"][:3] else .5, body=0)))
    actuator.scene = SimpleNamespace(container=np.eye(4))
    state = dict(bodies=[[0., 0., 0., 0., 0., 0., 1.] + [0.] * 6,
                         [1., 1., 1., 0., 0., 0., 1.] + [0.] * 6])
    held = np.eye(4)
    held[:3, 3] = 0.
    worst = actuator.placed_clearance(state, held)
    assert worst["gap_m"] == .25 and worst["body"] == 0
    actuator.pickup = None
    assert actuator.placed_clearance(state, held) is None


def test_vacuum_rebind_adopts_only_the_next_arrival():
    from luggage_newton.vacuum import Vacuum
    actuator = Vacuum.__new__(Vacuum)
    actuator.arrival = Arrival(f"carryon_{EPOCH}_1", 1)
    actuator.hold = None
    actuator.brake = None
    actuator.pending = None
    actuator.measurement = object()
    actuator.last_attach_record = {"box_id": "old"}
    actuator.mask = "empty"
    published = []
    actuator.publish = lambda reason="": published.append(reason)
    actuator.rebind(Arrival(f"carryon_{EPOCH}_3", 3))
    assert actuator.arrival == Arrival(f"carryon_{EPOCH}_3", 3)
    assert actuator.measurement is None and actuator.last_attach_record is None
    assert published == [""]
    for hold, brake, pending, arrival in (
            (object(), None, None, Arrival(f"carryon_{EPOCH}_5", 5)),
            (None, object(), None, Arrival(f"carryon_{EPOCH}_5", 5)),
            (None, None, object(), Arrival(f"carryon_{EPOCH}_5", 5)),
            (None, None, None, Arrival(f"carryon_{EPOCH}_1", 1)),
            (None, None, None, Arrival(f"other_{EPOCH}_5", 5))):
        state = Vacuum.__new__(Vacuum)
        state.arrival = Arrival(f"carryon_{EPOCH}_3", 3)
        state.hold, state.brake, state.pending = hold, brake, pending
        state.publish = lambda reason="": None
        with pytest.raises(ValueError, match="invalid sequential arrival"):
            state.rebind(arrival)


def test_runtime_counts_keep_staged_scenes_and_island_fixtures(tmp_path):
    import json
    from luggage_newton.runtime_audit import check_counts
    hello = {"epoch": EPOCH, "loaded": {}, "bodies": 3}
    counts = {"epoch": EPOCH, "models": 1, "meshes": 0, "solvers": 1,
              "intersections": 0, "exports": 0}
    (tmp_path / "runtime_counts.json").write_text(json.dumps(counts))
    assert check_counts(tmp_path, hello, arrivals=2)["solvers"] == 1
    with pytest.raises(ValueError, match="runtime asset calls"):
        hello["bodies"] = 1
        check_counts(tmp_path, hello, arrivals=2)
    del hello["bodies"]
    hello["pickup_loaded"] = {}
    counts["models"] = 2
    counts["solvers"] = 3
    (tmp_path / "runtime_counts.json").write_text(json.dumps(counts))
    assert check_counts(tmp_path, hello, arrivals=2)["solvers"] == 3


def test_second_hold_integrates_first_body_and_preserves_contacts(constraint):
    module, _ = constraint
    subject, stepper, session = _constraint(module)
    _prepare(subject)
    subject.entity(session, _entity(session, subject, "finalize", subject.arrival))
    arrival = Arrival(f"carryon_{EPOCH}_3", 3)
    subject.entity(session, _entity(session, subject, "spawn", arrival,
                   [vars(subject.arrival), vars(arrival)]))
    subject.poses = np.array([RELEASE_POSE, [0., 0., -50., 0., 0., 0., 1.]])
    stepper.current.body_qd[0, 0] = .125
    subject.switch(session, dict(session.packet("switch", session.seq),
                   arrival=vars(arrival), operation="attach",
                   measurement=vars(_measurement()), twist=[0.] * 6))
    assert stepper.current.body_qd[0, 0] == .125

    def integrate():
        assert stepper.current.body_q[1, 2] == -50.
        stepper.current.body_q[0, 2] = .25
        return 7

    stepper.advance = integrate
    channel = _FakeChannel()
    channel.push(dict(session.packet("rigid", session.seq + 1), arrival=vars(arrival),
                      pose=RELEASE_POSE, twist=[0.] * 6))
    joints = dict(base_fk={"suction_contact_frame": []}, tcp_velocity=[0.] * 6)
    assert subject.advance(channel, session, joints) == 7
    assert stepper.current.body_q[0, 2] == .25
    assert stepper.current.body_q[1, 2] == np.float32(RELEASE_POSE[2])


def test_arm_clearance_keeps_placed_bodies_and_excludes_parked():
    from research.newton_scene.motion_clearance import clearance
    seen = []

    def closest(frames, *, cargo_incumbent=None):
        x = frames["carryon"][0, 3]
        seen.append(x)
        return dict(gap_m=x)

    poses = [[x, 0., 0., 0., 0., 0., 1.] for x in (0., .2, -.1)]
    row = dict(seq=2, sim_ns=20, pose=poses[1], arrival=dict(generation=3),
               bodies=[p+[0.]*6 for p in poses])
    hit = clearance(SimpleNamespace(closest=closest), {}, np.eye(4), row)
    assert hit["body"] == 0 and hit["gap_m"] == 0.
    assert seen == [.2, 0.]
