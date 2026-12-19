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
    info = receive(channel)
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
        send(channel, dict(solver=engine, version=version, loaded=loaded, cargo_substeps=world.substeps))
        while True:
            command = receive(channel)
            if command == {"stop": True}:
                return
            active = command["active"]
            if type(active) is not int or not 1 <= active <= len(poses):
                raise ValueError("invalid free cargo count")
            if command["reset"] is not None:
                world.set_state(active - 1, *command["reset"])
            for row in range(active, len(poses)):
                world.set_state(row, poses[row], [0.] * 6)
            count = world.step(active - 1)
            states = [world.state(row) for row in range(active)]
            if type(count) is not int or count < 0:
                raise ValueError(f"invalid {engine} contact count")
            for pose, twist in states:
                if (len(pose) != 7 or len(twist) != 6 or not np.isfinite([*pose, *twist]).all()
                        or abs(np.linalg.norm(pose[3:]) - 1) > 1e-5):
                    raise ValueError(f"invalid {engine} state")
            send(channel, [states, count, world.floor_contacts])
    finally:
        world.close()


if __name__ == "__main__":
    _, engine, fd = sys.argv
    sys.argv = sys.argv[:1]
    with socket.socket(fileno=int(fd)) as channel:
        run(channel, engine)
