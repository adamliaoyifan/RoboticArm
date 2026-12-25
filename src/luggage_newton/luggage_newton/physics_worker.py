from hashlib import sha256
from pathlib import Path
import socket
import sys

import numpy as np

from session import receive, send


def triangles(path, expected, loaded):
    raw = Path(path).read_bytes()
    pin = sha256(raw).hexdigest()
    count = int.from_bytes(raw[80:84], "little")
    if pin != expected or not count or len(raw) != 84 + 50 * count:
        raise ValueError(f"changed or invalid STL {path}")
    loaded[path] = pin
    return np.ndarray((count, 3, 3), dtype="<f4", buffer=raw, offset=96, strides=(50, 12, 4)).copy()


def run(channel, engine):
    info = receive(channel)
    dynamic = info.get("until_saturation", False)
    if type(dynamic) is not bool or dynamic and (engine != "mujoco" or "poses" in info):
        raise ValueError("until-saturation requires an unstaged MuJoCo scene")
    if engine == "mujoco":
        from mujoco_world import World
        import mujoco
        version = mujoco.__version__
    elif engine == "isaaclab":
        from isaaclab_world import World
        import isaaclab
        version = isaaclab.__version__
    else:
        raise ValueError(engine)
    loaded = {}
    cargo, *static = [triangles(path, info["sha256"][path], loaded)
                      for path in (info["cargo"], *info["uld"])]
    poses = info.get("poses", [info["release"]])
    limit = None if engine == "mujoco" else 6
    if len(poses) < 1 or (limit is not None and len(poses) > limit) or poses[0] != info["release"]:
        raise ValueError("invalid staged scene")
    floor, = (p for p in info["uld"] if Path(p).name == "floor_box.stl")
    world = World(dict(info, deck_index=info["uld"].index(floor)), cargo, static)
    try:
        hello = dict(solver=engine, version=version, loaded=loaded, cargo_substeps=world.substeps)
        if dynamic:
            hello.update(until_saturation=True, bodies=1)
        send(channel, hello)
        size = len(poses)
        while True:
            command = receive(channel)
            if command == {"stop": True}:
                return
            if "attach" in command:
                if not dynamic or type(command["attach"]) is not int or command["attach"] != size - 1:
                    raise ValueError("invalid attach row")
                world.set_twist(size - 1, command["twist"])
                send(channel, dict(attached=size - 1))
                continue
            if "spawn" in command:
                if not dynamic or type(command["spawn"]) is not int or command["spawn"] != size:
                    raise ValueError("invalid next cargo row")
                world.spawn()
                send(channel, dict(spawned=size, state=world.state(size)))
                size += 1
                continue
            active = command["active"]
            held = command.get("held")
            if type(active) is not int or not 1 <= active <= size:
                raise ValueError("invalid free cargo count")
            if dynamic:
                if active != size or command["reset"] is not None:
                    raise ValueError("dynamic steps require the complete unchanged roster")
                count = world.step(active - 1, held=held)
            else:
                if held is not None:
                    raise ValueError("unexpected held sample in staged solve")
                if command["reset"] is not None:
                    world.set_state(active - 1, *command["reset"])
                for row in range(active, len(poses)):
                    world.set_state(row, poses[row], [0.] * 6)
                count = world.step(active - 1)
            states = [world.state(row) for row in range(active)]
            if held is not None:
                # Preserve the exact tool sample across MuJoCo's local angular conversion.
                states[-1] = held
            if type(count) is not int or count < 0:
                raise ValueError(f"invalid {engine} contact count")
            for pose, twist in states:
                if (len(pose) != 7 or len(twist) != 6 or not np.isfinite([*pose, *twist]).all()
                        or abs(np.linalg.norm(pose[3:]) - 1) > 1e-5):
                    raise ValueError(f"invalid {engine} state")
            reply = [states, count, world.floor_contacts]
            if dynamic:
                reply.extend([world.support_contacts, world.support_pairs])
            send(channel, reply)
    finally:
        world.close()


if __name__ == "__main__":
    _, engine, fd = sys.argv
    sys.argv = sys.argv[:1]
    with socket.socket(fileno=int(fd)) as channel:
        run(channel, engine)
