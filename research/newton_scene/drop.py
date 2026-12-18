"""Capture one headless Newton mesh drop in container_link coordinates."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[2]
PYTHON = Path.home() / ".local/share/elfin-envs/packing-pe-merged/bin/python3.12"

# Original world xyz + fixed-axis RPY from live/{a..f}10/world.sdf, verified
# against scripts/diagnostics/floor/fixtures/archive.json. No model URIs are used.
CONTAINER = [-1.5, .6, 0., 0., 0., -3.1415853071795863]
RELEASES = {
    "A": [-2.006366877331474, .9981026561961951, .7051122516583277,
          -1.3914425167627087e-10, -5.225198052016822e-11, -1.5713123306836232],
    "B": [-1.7403878710464138, .5028674890448173, .7050044259891307,
          -4.298520757186632e-08, -2.8642199723094564e-07, -.00038288177084090105],
    "C": [-1.9527827961794322, .4335195226690224, .7050331761488059,
          4.3736442776557555e-07, -1.8182278194167623e-07, -.0022012325383400436],
    "D": [-2.019945534787531, .9303956945180948, .7050202226606825,
          -1.3831269463082663e-10, 2.517346331387671e-10, -1.5713422841469618],
    "E": [-1.4115362609168276, .2952475106101606, .6506894847404,
          -.009885301743955653, .008546801026456219, -.0009549157987819258],
    "F": [-1.4146143103035933, .292561610590285, .6526515010918219,
          -.0034903261718673786, .004510572727288498, -.007028768690450538],
}
FLOOR = dict(center_m=[-.0051295, -.2378365, .520], size_m=[1.530001, 1.595001, .020])


def release(case):
    if case == "control":
        return [0., 0., .705, 0., 0., 0., 1.]
    world = RELEASES[case]
    inverse = Rotation.from_euler("xyz", CONTAINER[3:]).inv()
    xyz = inverse.apply(np.subtract(world[:3], CONTAINER[:3]))
    quat = (inverse * Rotation.from_euler("xyz", world[3:])).as_quat()
    return [*xyz, *quat]


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def analyze(out, info):
    # Unpacked rows are also the replay trace if the solver terminates early.
    states = np.fromfile(out / "steps.bin", "<f4").reshape(-1, 14)
    rows = np.fromfile(out / "contacts.bin", "<f4").reshape(-1, 19)
    count = states[:-1, 13].astype(np.int32)
    if len(count) != info["steps"] or count.sum() != len(rows):
        raise ValueError("incomplete trace")
    if not np.isfinite(states).all() or not np.isfinite(rows).all():
        raise ValueError("nonfinite trace")
    q = states[:, :7]
    rotation = Rotation.from_quat(q[:, 3:])
    rpy = rotation.as_euler("xyz", degrees=True)
    t = np.arange(len(q)) * info["dt"]
    delta = q[:, :3] - q[0, :3]
    tilt = np.max(abs(rpy[:, :2]), axis=1)
    np.savez_compressed(out / "steps.npz", time_s=t, pose=q, velocity=states[:, 7:13],
                        rpy_deg=rpy, tilt_deg=tilt, displacement_m=delta, contact_count=count)

    # Contacts refer to the pose BEFORE integration. Newton stores support
    # points in each body's local frame. Static points are already in container_link.
    step = np.repeat(np.arange(len(count)), count)
    if 'shape_receipt' in info:
        from .shape_roles import ordered_contacts
        rows, swap = ordered_contacts(info, rows)
        if swap.any():
            arm = rotation[step[swap]].apply(rows[swap, 2:5])
            rows[swap, 16:] = np.cross(arm, rows[swap, 13:16])
    pairs = rows[:, :2].astype(np.int32)
    if not np.all((pairs == 0).sum(axis=1) == 1) or np.any(pairs < 0) or np.any(
            pairs > len(info["uld"]) + bool(info["floor_box"])):
        raise ValueError("unexpected shape pair")
    points = rows[:, 2:8].reshape(-1, 2, 3).copy()
    if len(step):
        cargo = pairs == 0
        points[cargo] = rotation[step].apply(points[cargo]) + q[step, :3]
    normals = rows[:, 8:11]
    if not np.allclose(np.linalg.norm(normals, axis=1), 1., atol=1e-4):
        raise ValueError("non-unit contact normal")
    margins = rows[:, 11:13]
    depth = margins.sum(axis=1) - np.sum(normals * (points[:, 1] - points[:, 0]), axis=1)
    force = rows[:, 13:16]
    np.savez_compressed(out / "contacts.npz", step=step, shapes=pairs, points_m=points,
                        local_points_m=rows[:, 2:8].reshape(-1, 2, 3), normal=normals,
                        margins_m=margins, depth_m=depth, force_N=force, torque_Nm=rows[:, 16:])
    info.update(contacts=len(rows), peak_contacts=int(count.max()),
                peak_depth_m=float(depth.max(initial=0)), final_pose=q[-1].tolist(),
                peak_force_N=float(np.linalg.norm(force, axis=1).max(initial=0)))
    if t[-1] >= 5:
        stable = t >= 5
        xy = q[stable, :2]
        info.update(peak_tilt_deg_since_5s=float(tilt[stable].max()),
                    peak_drift_m_since_5s=float(np.linalg.norm(xy - xy[0], axis=1).max()),
                    z_range_m_since_5s=[float(f(q[stable, 2])) for f in (np.min, np.max)])
    if t[-1] >= 8:
        info["median_roll_deg_since_8s"] = float(np.median(rpy[t >= 8, 0]))
    if 'shape_receipt' not in info:
        for name in ("steps.bin", "contacts.bin"):
            (out / name).unlink()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cargo", type=Path, required=True, help="local binary STL in metres")
    parser.add_argument("--uld", type=Path, nargs="+", action="extend", required=True,
                        help="container_link binary STLs in metres")
    parser.add_argument("--floor-box", action="store_true", help="add the separate solid SDF floor")
    parser.add_argument("--case", choices=[*RELEASES, "control"], required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=120.)
    parser.add_argument("--dt", type=float, default=.005)
    parser.add_argument("--solver", choices=["XPBD", "Kamino"], default="XPBD")
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--contact-max", type=int, default=512)
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.seconds, args.dt, args.contact_max)):
        parser.error("duration, timestep and contact capacity must be finite and positive")
    steps = round(args.seconds / args.dt)
    if steps < 1 or not math.isclose(steps * args.dt, args.seconds, rel_tol=1e-12):
        parser.error("--seconds must be a positive integer multiple of --dt")
    out = args.out.resolve()
    out.mkdir(parents=True)
    manifest = out / "manifest.json"
    command = [str(PYTHON), "-I", "-u", str(Path(__file__).with_name("drop_newton.py")), str(out)]
    info = dict(status="running", start_unix=time.time(), command=[sys.executable, *sys.argv],
                cwd=os.getcwd(), runtime=command, commit=git("rev-parse", "HEAD"),
                dirty_count=len(git("status", "--porcelain").splitlines()),
                frame="container_link", case=args.case, release=release(args.case),
                cargo=str(args.cargo.resolve()), uld=[str(p.resolve()) for p in args.uld],
                floor_box=FLOOR if args.floor_box else None, dt=args.dt, steps=steps,
                mass_kg=8., inertia_kg_m2=[.148333, .243333, .308333], gravity_m_s2=-9.8,
                mu=.6, gap_m=.005, solver=args.solver, device=args.device,
                iterations=24 if args.solver == "XPBD" else None,
                contact_max=args.contact_max, capture_complete=False)
    try:
        inputs = [info["cargo"], *info["uld"]]
        if len(set(inputs)) != len(inputs):
            raise ValueError("duplicate STL path")
        info["sha256"] = {path: hashlib.sha256(Path(path).read_bytes()).hexdigest() for path in inputs}
        save(manifest, info)
        with (out / "runtime.log").open("w") as log:
            info["exit"] = subprocess.call(command, stdout=log, stderr=subprocess.STDOUT)
        if info["exit"]:
            raise RuntimeError(f"solver failed, see {out / 'runtime.log'}")
        info.update(json.loads((out / "runtime.json").read_text()))
        analyze(out, info)
        info.update(status="complete", capture_complete=True)
        print(f"{args.case} {steps} steps, {info['contacts']} contacts, RTF {info['rtf']:.3g}")
    except BaseException as exc:
        info.update(status="failed", error=str(exc))
        raise
    finally:
        info.update(end_unix=time.time(), inventory={p.name: p.stat().st_size
                    for p in out.iterdir() if p != manifest})
        save(manifest, info)


if __name__ == "__main__":
    main()
