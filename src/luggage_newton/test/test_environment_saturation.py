"""Exercise the CPU cargo subprocess without starting the live robot or ROS."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import socket
from types import SimpleNamespace

import pytest

from luggage_newton import bridge
from luggage_newton.entity import Arrival, Cargo, Measurement
from luggage_newton.session import Session, receive, send
from luggage_newton.step_trace import StepTraceWriter, iter_steps
from research.newton_scene.pickup_support import prepare


ROOT = Path(__file__).resolve().parents[3]
ASSETS = Path.home() / ".local/share/elfin-assets/newton/a5-492adf93-v1"


@pytest.fixture
def environment(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "research/packing_newton/devices"))
    from luggage_newton import environment
    return environment


@pytest.mark.parametrize("token,boxes", [("until-saturation", None), ("7", 7)])
@pytest.mark.parametrize("survey", [[], ["/survey.json"]])
def test_bridge_final_argument(monkeypatch, token, boxes, survey):
    calls = []
    node = SimpleNamespace(destroy_node=lambda: None)
    monkeypatch.setattr(bridge, "rclpy", SimpleNamespace(
        init=lambda **kw: None, create_node=lambda name: node, try_shutdown=lambda: None))
    monkeypatch.setattr(bridge, "run", lambda *args, **kw: calls.append((args, kw)))
    bridge.main(["root", "out", "assets", "python", "10", "12000", "mujoco", "cycle",
                 "off", "both", "start", *survey, token])
    args, kwargs = calls[0]
    assert args[9:] == ("both", "start", *survey)
    assert kwargs == dict(boxes=boxes)


@pytest.mark.parametrize("engine", ["newton", "isaaclab"])
def test_unbounded_mode_cannot_start_other_engines(environment, engine):
    with pytest.raises(ValueError, match="MuJoCo"):
        bridge.main(["root", "out", "assets", "python", "10", "12000", engine, "cycle",
                     "off", "both", "start", "until-saturation"])
    with pytest.raises(ValueError, match="MuJoCo"):
        with environment.physics(engine, dict(until_saturation=True)):
            pytest.fail("started another engine")


def test_no_box_limit_and_no_reuse_of_a_generation():
    cargo = Cargo(42, capacity=None)
    for i in range(100):
        box = cargo.spawn()
        assert box == Arrival(f"carryon_42_{2*i+1}", 2*i+1)
        cargo.sync(box, Measurement(.55, .4, .25, 1, True, 1.))
        cargo.attach(box)
        cargo.release(box)
        cargo.finalize(box)
    assert len(cargo.bodies) == 100
    cargo.generation = 2**31 - 2
    with pytest.raises(ValueError, match="generation"):
        cargo.spawn()


def test_large_roster_keeps_packet_boundaries():
    sender, receiver = socket.socketpair(type=socket.SOCK_SEQPACKET)
    sender.settimeout(3)
    receiver.settimeout(3)
    packet = dict(seq=1, bodies=[[i, *([.123456789] * 12)] for i in range(3000)])
    with sender, receiver, ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(receive, receiver)
        send(sender, packet)
        send(sender, {"seq": 2})
        assert pending.result() == packet
        assert receive(receiver) == {"seq": 2}


def test_bad_spawn_receipt_leaves_the_last_released_body_bound(environment):
    session = Session("carryon-A", 823, 10_000_000)
    session.seq = 9
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child:
        host.settimeout(2)
        info = dict(until_saturation=True, release=[0., 0., 1., 0., 0., 0., 1.])
        stepper = environment.CargoStepper(host, info)
        cycle = environment.StagedCargo(stepper, session, stepper.capacity)
        first = cycle.arrival
        cycle.cargo.sync(first, Measurement(.55, .4, .25, 1, True, 1.))
        cycle.cargo.attach(first)
        cycle.cargo.release(first)
        cycle.entity(session, dict(session.packet("entity", session.seq), operation="finalize",
                                   arrival=vars(first), bodies=[vars(first)]))
        before = cycle.observation()
        second = dict(model_name="carryon_823_3", generation=3)
        send(child, dict(spawned=1, state=[stepper.release, [1.] * 6]))
        with pytest.raises(ValueError):
            cycle.entity(session, dict(session.packet("entity", session.seq), operation="spawn",
                                       arrival=second, bodies=[vars(first), second]))
        assert host.gettimeout() == 2
        assert cycle.cargo.current is None and cycle.cargo.bodies == (first,)
        assert cycle.observation() == before


@pytest.mark.parametrize("boxes", [1, 2, 12])
def test_fixed_mujoco_worker_keeps_the_staged_trace_shape(environment, tmp_path, boxes):
    pytest.importorskip("mujoco")
    if not (ASSETS / "release.json").is_file():
        pytest.skip("approved carryon meshes unavailable")
    info, _ = prepare(ASSETS, tmp_path, 10, bodies=boxes, allow_unregistered=True)
    session = Session("carryon-A", 823, 10_000_000)
    with environment.physics("mujoco", info) as (stepper, hello):
        assert "until_saturation" not in info and "until_saturation" not in hello
        cycle = environment.StagedCargo(stepper, session, stepper.capacity)
        assert cycle.bodies == boxes
        cycle.advance_free()
        row = cycle.observation()
        assert "support_contacts" not in row and "support_pairs" not in row
        if boxes == 1:
            assert "bodies" not in row
        else:
            assert row["bodies"] == [row["pose"] + row["twist"]] + [
                p + [0.] * 6 for p in info["poses"][1:]]
        assert len(stepper.floor_contacts) == boxes


@pytest.mark.parametrize("ms", [5, 10])
def test_sequential_mujoco_worker_and_trace(environment, tmp_path, ms):
    pytest.importorskip("mujoco")
    if not (ASSETS / "release.json").is_file():
        pytest.skip("approved carryon meshes unavailable")
    info, _ = prepare(ASSETS, tmp_path, ms, bodies=None, allow_unregistered=True)
    assert info["until_saturation"] is True
    assert "poses" not in info and "staged_kernels" not in info
    session = Session("carryon-A", 823, ms * 1_000_000)
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    host.settimeout(2)
    child.settimeout(2)
    roster = []
    with (host, child, environment.physics("mujoco", info) as (stepper, hello),
          StepTraceWriter(tmp_path) as trace):
        assert hello["until_saturation"] is True and hello["bodies"] == 1
        assert hello["loaded"] == info["sha256"]
        cycle = environment.StagedCargo(stepper, session, stepper.capacity)

        def tick(held=None):
            if held:
                send(host, dict(session.packet("rigid", session.seq + 1), arrival=roster[-1],
                                pose=held[0], twist=held[1]))
            joints = dict(base_fk={"suction_contact_frame": []}, tcp_velocity=[0.] * 6)
            contacts = cycle.advance(child, session, joints)
            session.seq += 1
            if held:
                session.check(receive(host), "tool", session.seq)
                assert not contacts and stepper.floor_contacts[-1] == 0
            row = dict(session.packet("state", session.seq), contacts=contacts,
                       floor_contacts=stepper.floor_contacts, **cycle.observation())
            trace.write(row)
            return row

        def switch(op, **kwargs):
            packet = dict(session.packet("switch", session.seq), operation=op,
                          arrival=roster[-1], **kwargs)
            return cycle.switch(session, packet)

        def entity(op, arrival, bodies):
            request = dict(session.packet("entity", session.seq), operation=op,
                           arrival=arrival, bodies=bodies)
            assert cycle.entity(session, request) == dict(request, kind="entity_ack")

        for index in range(8):
            gen = 2 * index + 1
            arrival = dict(model_name=f"carryon_823_{gen}", generation=gen)
            if index:
                before = cycle.observation()
                with pytest.raises(ValueError):
                    entity("spawn", roster[-1], roster)
                with pytest.raises(ValueError):
                    entity("spawn", arrival, [*roster, dict(arrival, generation=float(gen))])
                assert cycle.observation() == before
                entity("spawn", arrival, [*roster, arrival])
                assert cycle.observation()["bodies"] == before["bodies"] + [info["release"] + [0.] * 6]
            roster.append(arrival)
            for _ in range(100 // ms):
                pickup = tick()
            assert pickup["contacts"] > 0 and pickup["phase"] == "PICKUP"
            assert pickup["support_contacts"][-1] == 0
            assert pickup["pose"] == pytest.approx(info["release"], abs=.01)
            with pytest.raises(ValueError):
                entity("finalize", arrival, roster)
            switch("attach", twist=[0.] * 6, measurement=vars(Measurement(.55, .4, .25, 1, True, 1.)))
            x, y = (-.325, .325)[index % 2], (-.55, .03)[index // 2 % 2]
            pose = [x, y, .755 + .25 * (index // 4), *info["release"][3:]]
            twist = [.01, 0., .02, 0., 0., .03]
            held = tick((pose, twist))
            assert held["bodies"][-1] == pose + twist and held["phase"] == "HELD"
            assert held["support_contacts"][-1] == 0
            if index:
                with pytest.raises(ValueError):
                    cycle.switch(session, dict(session.packet("switch", session.seq),
                                               operation="release", arrival=roster[-2]))
                assert cycle.observation()["phase"] == "HELD"
            receipt = switch("release")
            assert receipt["after"] == dict(pose=pose, twist=twist, held=False)
            released = tick()
            assert released["support_contacts"][-1] == 0
            assert released["twist"][2] == pytest.approx(.02 - .0098 * ms)
            assert released["twist"][5] == pytest.approx(.03, abs=1.e-5)
            for _ in range(600 // ms):
                released = tick()
            assert released["contacts"] > 0
            assert released["pose"][2] == pytest.approx(pose[2] - .1, abs=.015)
            assert all(released["floor_contacts"][:min(index + 1, 4)])
            assert all(released["support_contacts"])
            if index >= 4:
                assert released["floor_contacts"][index] == 0
                assert [index - 4, index, released["support_contacts"][index]] in released["support_pairs"]
            entity("finalize", arrival, roster)
            assert cycle.observation()["bodies"] == released["bodies"]
            with pytest.raises(ValueError):
                entity("finalize", arrival, roster)
            assert tick()["phase"] == "RELEASED"

    held_ids = []
    for seq, row in enumerate(iter_steps(tmp_path), 1):
        session.check(row, "state", seq)
        index = (row["arrival"]["generation"] - 1) // 2
        assert row["arrival"] == roster[index]
        assert len(row["bodies"]) == len(row["floor_contacts"]) == index + 1
        assert len(row["support_contacts"]) == index + 1
        for lower, upper, count in row["support_pairs"]:
            assert lower == upper - 4 and 0 < count == row["support_contacts"][upper]
            assert row["floor_contacts"][upper] == 0
            if row["phase"] == "HELD":
                assert index not in (lower, upper)
        assert row["bodies"][index] == row["pose"] + row["twist"]
        if row["phase"] == "HELD":
            held_ids.append(row["arrival"])
    assert seq == session.seq and held_ids == roster


@pytest.mark.parametrize("engine", ["newton", "isaaclab", "gazebo"])
def test_bounded_worker_rejects_other_engines_before_launch(environment, engine, monkeypatch):
    def unexpected(*args, **kwargs):
        pytest.fail("started another physics process")

    monkeypatch.setattr(environment.subprocess, "Popen", unexpected)
    with pytest.raises(ValueError, match="MuJoCo"):
        with environment.physics(engine, dict(until_saturation=False)):
            pytest.fail("accepted another engine")
