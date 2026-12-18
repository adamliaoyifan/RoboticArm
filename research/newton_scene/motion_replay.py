"""Replay measured arm steps through Newton, MoveIt and independent URDF kinematics."""
import argparse
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
import subprocess

import numpy as np

from luggage_planning.joint_operation.tool_arm_acm_policy import (
    TOOL_COLLISION_LINKS, MOVING_ARM_COLLISION_LINKS)
from luggage_planning.motion.offline_ik import Urdf
from .cell_scene import compare_fk
from .control_audit import RELEASE, load, require
from .drop import PYTHON, ROOT


def model_inputs(assets):
    root = assets
    release = (root / "release.json").read_bytes()
    require(sha256(release).hexdigest() == RELEASE, "wrong N02")
    pins = json.loads(release)["evidence_sha256"]
    for key in ("fk/report.json", "fk/scene.urdf", "fk/scene.srdf", "model.json"):
        require(sha256((root/key).read_bytes()).hexdigest() == pins[key], key)
    report = load(root/"fk/report.json")
    return root, report


def inputs(assets, case):
    root, report = model_inputs(assets)
    hello = load(case/"hello.json")
    m = load(case/"manifest.json")
    require(m["outcome"] == "ARM_SESSION_COMPLETE" and m["release"] == hello["release"] == RELEASE,
            "wrong motion or release")
    rows = [json.loads(row) for row in (case/"steps.jsonl").read_text().splitlines()]
    require(len(rows) == m["steps"] and m["dt_ms"] in (5, 10), "missing states")
    for i, row in enumerate(rows, 1):
        require(row["seq"] == i and row["sim_ns"] == i*m["dt_ms"]*1000000
                and row["epoch"] == hello["epoch"], f"wrong timestamp or session {i}")
        if m["stage"] == "08c":
            require("base_fk" in row and "clearance" in row, f"missing live geometry {i}")
    return root, report, rows


def check_joints(q, bounds):
    limits = np.asarray(bounds)
    require(q.ndim == 2 and q.shape[1] == 6 and len(q) and np.isfinite(q).all(), "bad joints")
    require((q >= limits[:, 0]).all() and (q <= limits[:, 1]).all(), "joint limits")
    require((np.abs(np.diff(q, axis=0)) < np.pi).all(), "joint winding")


class ArmScene:
    def __init__(self, assets):
        from .motion_clearance import movement_scene
        root, report = model_inputs(assets)
        arm = Urdf((root/"fk/scene.urdf").read_text())
        self.base = arm.tcp(np.zeros(6), arm.path_to("elfin_base_link"))
        require(np.allclose(self.base, report["frames"]["elfin_base_link"], atol=5e-6, rtol=0),
                "base disagrees with scene")
        self.container = np.asarray(report["frames"]["container_link"])
        self.names = set(report["views"]["pickup_observe_sim"]["world_from_link"])
        tools = list(product(TOOL_COLLISION_LINKS, MOVING_ARM_COLLISION_LINKS))
        self.mesh = movement_scene(root, report, self.names, tools)

    def inspect(self, state):
        from .motion_clearance import clearance
        links = state["base_fk"]
        require(links.keys() == self.names, "incomplete Newton link poses")
        world = {name: self.base @ tf for name, tf in links.items()}
        return clearance(self.mesh, world, self.container, state)


def kinematics(root, report, rows, out):
    joints = np.asarray([r["q"] for r in rows])
    urdf = root/"fk/scene.urdf"
    arm = Urdf(urdf.read_text())
    check_joints(joints, arm.joint_limits())
    names = sorted(report["views"]["pickup_observe_sim"]["world_from_link"])
    paths = {k: arm.path_to(k) for k in names}
    base = arm.tcp(joints[0], paths["elfin_base_link"])
    require(np.allclose(base, report["frames"]["elfin_base_link"], atol=5e-6, rtol=0),
            "base disagrees with scene")
    pairs = list(product(TOOL_COLLISION_LINKS, MOVING_ARM_COLLISION_LINKS))
    with (out/"samples.txt").open("x") as f:
        print(len(pairs), file=f)
        for tool, link in pairs:
            print(tool, link, file=f)
        for i, q in enumerate(joints, 1):
            print(i, *q, file=f)
    binary = ROOT/"install/luggage_newton/lib/luggage_newton/check_motion"
    with (out/"moveit.log").open("x") as log:
        subprocess.run([binary, urdf, root/"fk/scene.srdf", out/"samples.txt", out/"moveit.txt"],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    (out/"scene.urdf").write_bytes(urdf.read_bytes())
    (out/"joints.json").write_text(json.dumps({str(r["seq"]): r["q"] for r in rows}))
    with (out/"newton.log").open("x") as log:
        subprocess.run([PYTHON, "-I", Path(__file__).with_name("cell_fk.py"), out],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    frames = load(out/"base_fk.json")
    worst = np.zeros(2)
    world = np.empty((len(rows), len(names), 4, 4))
    with (out/"moveit.txt").open() as f:
        links = f.readline().split()
        require(sorted(links) == sorted([*names, "world"]), "MoveIt link inventory")
        for i, (line, q) in enumerate(zip(f, joints, strict=True)):
            values = np.fromstring(line, sep=" ")
            require(values[0] == i+1, "MoveIt time mismatch")
            matrices = values[1:].reshape(len(links), 3, 4)
            mv = {k: np.vstack((tf, [0, 0, 0, 1]))
                  for k, tf in zip(links, matrices, strict=True) if k != "world"}
            expected = {k: arm.tcp(q, path) for k, path in paths.items()}
            observed = {k: base @ value for k, value in frames[str(i+1)].items()}
            if "base_fk" in rows[i]:
                require(frames[str(i+1)] == rows[i]["base_fk"], f"live FK differs at {i+1}")
            for candidate in (mv, observed):
                errors = compare_fk(expected, candidate)
                worst = np.maximum(worst, np.max(list(errors.values()), axis=0))
            world[i] = [observed[k] for k in names]
    np.savez(out/"world.npz", names=names, transforms=world, stamps=[r["sim_ns"] for r in rows])
    return dict(steps=len(rows), links=names, tool_pairs=pairs, max_translation_m=worst[0],
                max_rotation_matrix_error=worst[1], moveit_sha256=sha256(binary.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ("assets", "case", "out"):
        parser.add_argument(field, type=Path)
    args = parser.parse_args()
    root, report, rows = inputs(args.assets, args.case)
    args.out.mkdir(parents=True)
    result = kinematics(root, report, rows, args.out)
    (args.out/"fk.json").write_text(json.dumps(result, indent=2))
    from .motion_clearance import check_path
    clearance = check_path(root, report, rows, args.out, result["tool_pairs"])
    (args.out/"distances.json").write_text(json.dumps(clearance, indent=2))


if __name__ == "__main__":
    main()
