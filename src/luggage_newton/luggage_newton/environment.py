"""Fixed and growing carryon scenes with a shared S20 ownership and step protocol."""
from contextlib import contextmanager
from pathlib import Path
import socket
import subprocess

from attachment import Switches
from .entity import Phase
from .inputs import MUJOCO_PYTHON, RELEASE, digest, physics_environment
from .session import receive, send


class CargoStepper:
    def __init__(self, channel, info):
        self.channel = channel
        self.release = info["release"]
        self.states = [[pose, [0.] * 6] for pose in info.get("poses", [self.release])]
        self.capacity = None if info.get("until_saturation") else len(self.states)
        self.floor_contacts = [0] * len(self.states)
        if self.capacity is None:
            self.support_contacts = [0]
            self.support_pairs = []
        self.needs_reset = False

    def state(self, row):
        return self.states[row]

    def spawn(self, index):
        if self.capacity is not None or index != len(self.states):
            raise ValueError("invalid next cargo row")
        previous = self.channel.gettimeout()
        self.channel.settimeout(30)
        try:
            send(self.channel, dict(spawn=index))
            receipt = receive(self.channel)
        finally:
            self.channel.settimeout(previous)
        if receipt != dict(spawned=index, state=[self.release, [0.] * 6]):
            raise ValueError("invalid physical spawn")
        self.states.append(receipt["state"])
        self.floor_contacts = [*self.floor_contacts, 0]
        self.support_contacts = [*self.support_contacts, 0]

    def advance(self, active=1, *, held=None):
        reset = self.states[active - 1] if self.needs_reset else None
        request = dict(active=active, reset=reset)
        if held is not None:
            request["held"] = held
        send(self.channel, request)
        reply = receive(self.channel)
        if self.capacity is None:
            states, count, floor, support, pairs = reply
            if len(support) != active:
                raise ValueError("missing cargo support")
            self.support_contacts, self.support_pairs = support, pairs
        else:
            states, count, floor = reply
        if len(states) != active or len(floor) != active:
            raise ValueError("missing free cargo state")
        self.floor_contacts = floor + [0] * (len(self.states) - active)
        self.states[:active] = states
        self.needs_reset = False
        return count


class StagedCargo(Switches):
    def observation(self):
        state = super().observation()
        if self.cargo.capacity is None:
            state.update(support_contacts=self.body.support_contacts,
                         support_pairs=self.body.support_pairs)
        return state

    def _place(self, index):
        if self.cargo.capacity is None:
            return self.body.spawn(index)
        self.body.states[index] = [self.body.release, [0.] * 6]
        self.body.needs_reset = True

    def read(self):
        pose, twist = self.body.state(self.index)
        return dict(pose=pose, twist=twist, held=self.cargo.phase is Phase.HELD)

    def apply_attach_twist(self, value):
        if self.cargo.capacity is None:
            send(self.body.channel, dict(attach=self.index, twist=value))
            if receive(self.body.channel) != dict(attached=self.index):
                raise ValueError("invalid physical attach")
        else:
            self.body.needs_reset = True
        self.body.states[self.index][1] = value

    def advance_free(self):
        return self.body.advance(self.index + 1)

    def advance_held(self, sample, joints):
        # Only released bodies participate in the solve during a rigid hold.
        if self.cargo.capacity is None:
            return self.body.advance(self.index + 1, held=[sample["pose"], sample["twist"]])
        self.body.needs_reset = False
        if self.index:
            self.body.advance(self.index)
        self.body.floor_contacts[self.index] = 0
        self.body.states[self.index] = [sample["pose"], sample["twist"]]
        self.body.needs_reset = True
        return 0  # The held body is outside the solver.


def physics(engine, info):
    if engine != "mujoco":
        raise ValueError("MuJoCo is the only production physics engine")
    worker = Path(__file__).with_name("physics_worker.py")
    return cargo_process([str(MUJOCO_PYTHON), "-u", str(worker)], physics_environment(), info)


@contextmanager
def cargo_process(launcher, env, info):
    host, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with host, child:
        command = [*launcher, str(child.fileno())]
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
                raise RuntimeError("cargo worker failed")
        finally:
            host.close()
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def run_world(cargo, channel, session, assets, ms, info, acceleration, platform_sha, drive):
    arm = None
    if acceleration is not None:
        from arm import Arm
        arm = Arm(assets, info["dt"], acceleration)
    with cargo as (stepper, hello):
        constraint = None
        if platform_sha:
            constraint = StagedCargo(stepper, session, stepper.capacity)
            hello.update(arrival=vars(constraint.arrival), bodies=constraint.bodies, platform_sha256=platform_sha)
        send(channel, dict(session.packet("hello", 0), release=RELEASE,
                           assets_sha256=digest(assets / "manifest.json"),
                           initial=info["release"], **hello))
        drive(channel, session, ms, stepper, arm, constraint)
