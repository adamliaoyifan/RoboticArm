"""Run the historical Isaac Lab handoff fixture outside the installed bridge."""
import json
from pathlib import Path
import socket
import sys


def handoff():
    root = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(root / "research/packing_newton/devices"))
    import live
    from luggage_newton.environment import cargo_process, run_world
    from luggage_newton.inputs import physics_environment
    from luggage_newton.session import Session

    fd, assets, epoch, ms, mode, folder, *spec = sys.argv[1:]
    info, platform_sha = live.scene(Path(assets), int(ms), Path(folder), spec)
    if info.get("until_saturation") or not 1 <= len(info.get("poses", [info["release"]])) <= 6:
        raise ValueError("invalid staged scene")
    session = Session("carryon-A", int(epoch), int(ms) * 1_000_000)
    env = physics_environment()
    lab = Path(env.get("ISAACLAB_PATH", Path.home() / "IsaacLab"))
    sim = (lab / "_isaac_sim").resolve(strict=True)
    env.update(PYTHONPATH=str(lab / "source/isaaclab"), ISAAC_PATH=str(sim),
               CARB_APP_PATH=str(sim / "kit"), EXP_PATH=str(sim / "apps"),
               RESOURCE_NAME="IsaacSim")
    launcher = ["/bin/bash", "-ec", (
        'source "$ISAAC_PATH/setup_python_env.sh"\n'
        'export LD_PRELOAD="$ISAAC_PATH/kit/libcarb.so"\n'
        'exec "$ISAAC_PATH/kit/python/bin/python3" "$@"'
    ), "isaaclab"]
    worker = Path(__file__).with_name("isaaclab_world.py")
    cargo = cargo_process([*launcher, "-u", str(worker)], env, info)
    with socket.socket(fileno=int(fd)) as channel:
        run_world(cargo, channel, session, Path(assets), int(ms),
                  info, json.loads(mode), platform_sha, live.drive)


if __name__ == "__main__":
    handoff()
