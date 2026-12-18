"""PR09a diagnostic. Start from N01 released A, keep its dynamics across pickup changes."""
from contextlib import contextmanager
import json
import time

from .entity import Cargo, Phase
from .session import receive, send


def released_fixture(epoch):
    cargo = Cargo(epoch)
    cargo.spawn()
    cargo.phase = Phase.RELEASED
    return cargo


@contextmanager
def open_services(node, session, channel, output, info, platform):
    from luggage_msgs.msg import DetectedLuggage
    import numpy as np
    from scipy.spatial.transform import Rotation
    from .pickup_loop import services

    epoch = session.identity["epoch"]
    cargo = released_fixture(epoch)
    first = cargo.current
    world = np.array(platform["world_from_container"])

    spawn_step = None

    def commit(operation, arrival, pending, submitted_ns, removal):
        nonlocal spawn_step
        if operation == "clear" and session.seq == spawn_step:
            return "pickup has no physical sample"
        boundary_ns = time.monotonic_ns()
        request = dict(session.packet("entity", session.seq), operation=operation,
                       arrival=vars(arrival), bodies=[vars(a) for a in pending.bodies])
        timeout = 120
        if removal:
            refusal = removal.prepare(session, platform)
            if refusal:
                return refusal
            timeout = removal.remaining()
            if timeout <= 0:
                return "FEEDER_REMOVAL_DEADLINE"
        channel.settimeout(timeout)
        send(channel, request)
        if removal:
            channel.settimeout(max(0., removal.remaining()))
        receipt = receive(channel)
        ack_ns = time.monotonic_ns()
        session.check(receipt, "entity_ack", session.seq)
        if receipt != dict(request, kind="entity_ack"):
            raise RuntimeError("physical membership mismatch")
        if operation == "spawn":
            spawn_step = session.seq
        receipt.update(submitted_ns=submitted_ns, boundary_ns=boundary_ns, ack_ns=ack_ns)
        if removal:
            receipt["removal"] = removal.folder.name
            removal.confirm(receipt)
        log.write(json.dumps(receipt) + "\n")

    def ground_truth(arrival):
        pose = (info if arrival == first else platform)["release"]
        xyz = world[:3, :3] @ pose[:3] + world[:3, 3]
        q = Rotation.from_matrix(world[:3, :3]) * Rotation.from_quat(pose[3:])
        box = DetectedLuggage(id=arrival.model_name, width=.55, depth=.4, height=.25)
        box.header.frame_id = "world"
        box.pose.position.x, box.pose.position.y, box.pose.position.z = map(float, xyz)
        quat = box.pose.orientation
        quat.x, quat.y, quat.z, quat.w = map(float, q.as_quat())
        return box

    with (output / "entities.jsonl").open("x", buffering=1) as log:
        with services(node, commit, cargo, ground_truth, output) as dispatch:
            yield dispatch
