"""Staged carryon physics with the same S20, ownership and step protocol as Kamino."""
from contextlib import contextmanager
import os
from pathlib import Path
import socket
import subprocess

from attachment import Switches
from .entity import Phase
from .inputs import digest, RELEASE
from .session import receive, send


class CargoStepper:
    def __init__(self, channel, info):
        self.channel = channel
        self.release = info["release"]
        self.states = [[pose, [0.] * 6] for pose in info.get("poses", [self.release])]
        self.floor_contacts = [0] * len(self.states)
        self.needs_reset = False

    def state(self, row):
        return self.states[row]

    def advance(self, active=1):
        reset = self.states[active - 1] if self.needs_reset else None
        send(self.channel, {"active": active, "reset": reset})
        states, count, floor = receive(self.channel)
        if len(states) != active or len(floor) != active:
            raise ValueError("missing free cargo state")
        self.floor_contacts = floor + [0] * (len(self.states) - active)
        self.states[:active] = states
        self.needs_reset = False
        return count


class StagedCargo(Switches):
    def _place(self):
        self.body.states[self.index] = [self.body.release, [0.] * 6]
        self.body.needs_reset = True

    def read(self):
        pose, twist = self.body.state(self.index)
        return dict(pose=pose, twist=twist, held=self.cargo.phase is Phase.HELD)

    def set_twist(self, value):
        self.body.states[self.index][1] = value
        self.body.needs_reset = True

    def advance_free(self):
        return self.body.advance(self.index + 1)

    def advance_held(self, sample, joints):
        # Only released bodies participate in the solve during a rigid hold.
        self.body.needs_reset = False
        if self.index:
            self.body.advance(self.index)
        self.body.floor_contacts[self.index] = 0
        self.body.states[self.index] = [sample["pose"], sample["twist"]]
        self.body.needs_reset = True
        return 0  # The held body is outside the solver.


@contextmanager
def physics(engine, info):
    env = dict(os.environ)
    for name in ("LD_LIBRARY_PATH", "PYTHONPATH", "PYTHONHOME", "PYTHONEXE"):
        env.pop(name, None)
    if engine == "isaaclab":
        lab = Path(env.get("ISAACLAB_PATH", Path.home() / "IsaacLab"))
        sim = (lab / "_isaac_sim").resolve(strict=True)
        env.update(PYTHONPATH=str(lab / "source/isaaclab"), ISAAC_PATH=str(sim),
                   CARB_APP_PATH=str(sim / "kit"), EXP_PATH=str(sim / "apps"),
                   RESOURCE_NAME="IsaacSim")
        # python.sh forks Kit. Exec it so timeout handling owns the actual worker.
        launcher = ["/bin/bash", "-ec", (
            'source "$ISAAC_PATH/setup_python_env.sh"\n'
            'export LD_PRELOAD="$ISAAC_PATH/kit/libcarb.so"\n'
            'exec "$ISAAC_PATH/kit/python/bin/python3" "$@"'
        ), "isaaclab"]
    elif engine == "mujoco":
        launcher = ["/usr/bin/python3"]
    else:
        raise ValueError(f"unsupported cargo engine {engine}")
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child:
        script = Path(__file__).with_name("physics_worker.py")
        command = [*launcher, "-u", script, engine, str(child.fileno())]
        process = subprocess.Popen(command, env=env, pass_fds=(child.fileno(),))
        child.close()
        try:
            host.settimeout(150)
            send(host, info)
            hello = receive(host)
            host.settimeout(2)
            yield CargoStepper(host, info), hello
            send(host, {"stop": True})
            if process.wait(timeout=12):
                raise RuntimeError(f"{engine} worker failed")
        finally:
            host.close()
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def run_world(engine, channel, session, assets, ms, info, acceleration, platform_sha, drive):
    arm = None
    if acceleration is not None:
        from arm import Arm
        arm = Arm(assets, info["dt"], acceleration)
    with physics(engine, info) as (stepper, hello):
        constraint = None
        if platform_sha:
            constraint = StagedCargo(stepper, session, len(stepper.states))
            hello.update(arrival=vars(constraint.arrival), bodies=constraint.bodies, platform_sha256=platform_sha)
        send(channel, dict(session.packet("hello", 0), release=RELEASE,
                           assets_sha256=digest(assets / "manifest.json"),
                           initial=info["release"], **hello))
        drive(channel, session, ms, stepper, arm, constraint)
