import json
import os
from pathlib import Path
import socket
import subprocess

import pytest

from luggage_newton.control import accelerations
from luggage_newton.inputs import digest
from luggage_newton.session import Session, exclusive_world, receive, send
from research.newton_scene.pickup_support import prepare


ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize("engine", ["mujoco", "isaaclab"])
@pytest.mark.parametrize("ms", [5, 10])
@pytest.mark.parametrize("boxes", [1, 2])
def test_environment_handoff(tmp_path, engine, ms, boxes):
    handoff(tmp_path, engine, ms, boxes)


@pytest.mark.parametrize("ms", [5, 10])
def test_mujoco_growing_handoff(tmp_path, ms):
    handoff(tmp_path, "mujoco", ms, None)


def handoff(tmp_path, engine, ms, boxes):
    if not os.environ.get("ELFIN_TEST_ASSETS") or not os.environ.get("ELFIN_TEST_NEWTON_PYTHON"):
        pytest.skip("set ELFIN_TEST_ASSETS and ELFIN_TEST_NEWTON_PYTHON for live engine tests")
    assets = Path(os.environ["ELFIN_TEST_ASSETS"]).resolve()
    platform, _ = prepare(assets, tmp_path, ms, bodies=boxes, allow_unregistered=boxes is None)
    path = tmp_path / "platform.json"
    path.write_text(json.dumps(platform, indent=2))
    session = Session("carryon-A", 823, ms * 1_000_000)
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child, exclusive_world():
        host.settimeout(180)
        worker = ROOT / "research/packing_newton/devices/live.py"
        if engine == "isaaclab":
            worker = Path(__file__).with_name("isaaclab_handoff.py")
        cmd = [os.environ["ELFIN_TEST_NEWTON_PYTHON"], "-I", "-u", worker, str(child.fileno()),
               assets, "823", str(ms), json.dumps(accelerations(ROOT)), tmp_path,
               json.dumps(platform), "cycle"]
        process = subprocess.Popen(cmd, pass_fds=(child.fileno(),), start_new_session=True)
        child.close()
        try:
            hello = receive(host)
            session.check(hello, "hello", 0)
            assert hello["solver"] == engine and hello["loaded"] == platform["sha256"]
            assert hello["platform_sha256"] == digest(path)
            row = session.advance(host)
            assert len(row["q"]) == len(row["dq"]) == 6
            goal = row["q"].copy()
            goal[0] += .01
            initial = row["q"][0]

            def step(cycle=None):
                target = goal if session.seq * ms % 10 == 0 else None
                return session.advance(host, target, cycle)

            for _ in range(1000 // ms):
                row = step()
            assert row["q"][0] == pytest.approx(initial + .01, abs=1.e-5)
            assert row["phase"] == "PICKUP" and row["contacts"] > 0
            assert row["pose"][2] == pytest.approx(platform["release"][2], abs=.01)
            arrival = hello["arrival"]

            def switch(op, **fields):
                send(host, dict(session.packet("switch", session.seq), operation=op,
                                arrival=arrival, **fields))
                result = receive(host)
                session.check(result, "switched", session.seq)
                return result

            measured = dict(width=.55, depth=.4, height=.25, height_source=1, yaw_valid=True, stamp_sec=1.)
            assert switch("attach", measurement=measured, twist=[0.] * 6)["after"]["held"]
            pose = row["pose"].copy()
            if boxes != 1:
                if boxes is None:
                    assert hello["until_saturation"] and hello["bodies"] == 1
                    assert len(row["bodies"]) == 1 and "poses" not in platform
                else:
                    assert row["bodies"][1][:7] == platform["poses"][1]
                pose[:2] = [-.45, -.30]  # First release over the ULD floor.
            pose[2] += .1
            twist = [.03, 0., .1, 0., 0., .4]

            class Hold:
                hold = True

                def sample(self, tool):
                    return dict(session.packet("rigid", tool["seq"]), arrival=arrival, pose=pose, twist=twist)

            held = step(Hold())
            assert held["phase"] == "HELD" and held["pose"] == pose
            assert not switch("release")["after"]["held"]
            released = step()
            assert released["phase"] == "RELEASED"
            assert released["twist"][:3] == pytest.approx([.03, 0., .1 - .0098 * ms], abs=.001)
            assert released["twist"][5] == pytest.approx(.4, abs=.001)
            if boxes != 1:
                first = arrival
                arrival = dict(model_name="carryon_823_3", generation=3)
                for op, current, bodies in [("finalize", first, [first]), ("spawn", arrival, [first, arrival])]:
                    send(host, dict(session.packet("entity", session.seq), operation=op,
                                    arrival=current, bodies=bodies))
                    session.check(receive(host), "entity_ack", session.seq)
                second = step()
                assert second["arrival"] == arrival and second["phase"] == "PICKUP"
                assert second["pose"] == second["bodies"][1][:7]
                assert second["pose"] == pytest.approx(platform["release"], abs=.01)
                assert second["bodies"][0][9] == pytest.approx(.1 - 2 * .0098 * ms, abs=.001)
                switch("attach", measurement=measured, twist=[0.] * 6)
                pose = second["pose"].copy()
                pose[2] += .1
                held = step(Hold())
                assert held["bodies"][1] == pose + twist
                assert held["bodies"][0][9] == pytest.approx(.1 - 3 * .0098 * ms, abs=.001)
                # Keep the second box in the air while the first settles. Its
                # contacts cannot serve as support for the active arrival.
                for _ in range(1000 // ms):
                    held = step(Hold())
                assert held["bodies"][0][2] == pytest.approx(.655, abs=.02)
                assert held["contacts"] == 0
                if boxes is None:
                    floor, suspended = held["support_contacts"]
                    assert floor > 0 and suspended == 0 and held["support_pairs"] == []
                switch("release")
                released = step()
                assert released["contacts"] == 0
                assert released["bodies"][1][9] == pytest.approx(.1 - .0098 * ms, abs=.001)
                assert released["bodies"][0][2] == pytest.approx(.655, abs=.02)
            else:
                for _ in range(1000 // ms):
                    row = step()
                assert row["contacts"] > 0 and row["pose"][2] < pose[2] - .08
            send(host, session.packet("stop", session.seq))
            assert process.wait(timeout=25) == 0
        finally:
            host.close()
            subprocess.run([ROOT / "scripts/stop_sim.sh", "--owned-pgid", str(process.pid),
                            "--pidfile", tmp_path / "worker.pid", "--wait", "2"], check=True)
            process.wait(timeout=10)
