"""Drive the MuJoCo cargo worker and isolated S20 arm on a single clock."""
import json
from pathlib import Path
import socket
import sys


ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(Path(__file__).parent), str(ROOT / "src/luggage_newton"), str(ROOT / "research/newton_scene")]
from luggage_newton.environment import physics, run_world
from luggage_newton.inputs import checked, digest, fixture
from luggage_newton.session import Session, receive, send


def scene(assets, ms, folder, spec):
    info, _ = fixture(assets, ms)
    if not spec:
        return info, None
    if len(spec) != 2 or spec[1] != "cycle":
        raise ValueError("expected a MuJoCo cycle scene")
    platform = folder / "platform.json"
    platform_sha = digest(platform)
    measured = checked(platform, platform_sha)
    if measured != json.loads(spec[0]):
        raise ValueError("worker and sensor platform mismatch")
    if measured["parent_sha256"] != info["candidate_sha256"] or measured["dt"] != info["dt"]:
        raise ValueError("cycle model mismatch")
    return measured, platform_sha


def drive(channel, session, ms, stepper, arm, constraint):
    while True:
        request = receive(channel)
        if request == session.packet("stop", session.seq):
            return
        if constraint and request.get("kind") == "switch":
            send(channel, constraint.switch(session, request))
            continue
        if constraint and request.get("kind") == "entity":
            send(channel, constraint.entity(session, request))
            continue
        session.check(request, "step", session.seq + 1)
        expect_target = bool(arm and session.seq and session.seq * ms % 10 == 0)
        if ("target" in request) != expect_target:
            raise RuntimeError("command and control ticks differ")
        joints = arm.advance(request.get("target")) if arm else {}
        if constraint:
            index = arm.arm.links.index("suction_contact_frame")
            joints["tcp_velocity"] = arm.arm.state.body_qd.numpy()[index].tolist()
            count = constraint.advance(channel, session, joints)
        else:
            count = stepper.advance()
        session.seq += 1
        state = dict(session.packet("state", session.seq), contacts=count, **joints)
        if constraint is not None:
            state.update(constraint.observation())
        else:
            state["pose"], state["twist"] = stepper.state(0)
        state["floor_contacts"] = stepper.floor_contacts
        send(channel, state)


if __name__ == "__main__":
    fd, assets, epoch, ms, mode, folder, *spec = sys.argv[1:]
    session = Session("carryon-A", int(epoch), int(ms) * 1_000_000)
    info, platform_sha = scene(Path(assets), int(ms), Path(folder), spec)
    with socket.socket(fileno=int(fd)) as channel:
        run_world(physics("mujoco", info), channel, session, Path(assets), int(ms),
                  info, json.loads(mode), platform_sha, drive)
