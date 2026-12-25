"""Check the N02 pickup placement on its actual platform, without an arm or vacuum."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_newton.inputs import RELEASE, checked, fixture
from .body_balance import balance, intervals
from .control_audit import load, require
from .drop import PYTHON


def read_platform(root):
    pins = checked(root/"release.json", RELEASE)["evidence_sha256"]
    report = checked(root/"fk/report.json", pins["fk/report.json"])
    model = checked(root/"model.json", pins["model.json"])
    view = "pickup_observe_sim"
    with np.load(root/"world_mesh.npz") as mesh:
        triangles = mesh["vertices"][mesh["faces"]]
    require(sha256(triangles.tobytes()).hexdigest() == model["snapshots"][view]["world_sha256"],
            "unapproved N02 triangles")
    parts = {}
    start = 0
    for name, count in model["triangles_by_shape"].items():
        if name in ("pickup_platform", "carryon"):
            parts[name] = triangles[start:start+count].astype(float)
        start += count
    tf = np.linalg.inv(report["frames"]["container_link"])
    return parts["pickup_platform"], parts["carryon"], tf


def platform_stl(triangles):
    require(triangles.shape == (12, 3, 3) and np.isfinite(triangles).all(), "invalid deck")
    records = np.zeros(len(triangles), dtype=[("n", "<3f"), ("p", "<9f"), ("attr", "<u2")])
    records["p"] = triangles.reshape(-1, 9)
    return bytes(80) + len(records).to_bytes(4, "little") + records.tobytes()


def prepare(assets, out, ms, bodies=1, *, allow_unregistered=False):
    spec, kernels, deck = platform_inputs(assets, out, ms, bodies, allow_unregistered=allow_unregistered)
    with Path(spec["floor_path"]).open("xb") as stream:
        stream.write(deck)
    return spec, kernels


def platform_inputs(assets, out, ms, bodies, *, allow_unregistered):
    if bodies is None and not allow_unregistered:
        raise ValueError("until-saturation requires MuJoCo")
    info, kernels = fixture(assets, ms)
    platform, bag, frame = read_platform(assets)
    points = bag.reshape(-1, 3)
    require(points[:, 2].min() == platform[:, :, 2].max(), "pickup and platform do not touch")
    centre = (points.max(0) + points.min(0)) / 2
    r, t = frame[:3, :3], frame[:3, 3]
    pose = [*(r @ centre + t), *Rotation.from_matrix(r).as_quat()]
    deck = platform_stl(platform @ r.T + t)
    path = out/"pickup_platform.stl"
    spec = {k: info[k] for k in ("frame", "dt", "gravity_m_s2", "floor_box", "mass_kg",
            "inertia_kg_m2", "mu", "gap_m", "solver", "device", "contact_max", "iterations",
            "instances", "static_first", "cargo_shapes", "common_anchors", "cargo",
            "swept_contacts", "keep_separated")}
    pins = {**info["sha256"], str(path): sha256(deck).hexdigest()}
    if bodies is not None and bodies > 1:
        from .candidate_inputs import registration, registered_kernels
        if not allow_unregistered:
            require(1 < bodies <= 6, "staged solver capacity is six registered bodies")
        spec.update(registration({"uld": [*info["uld"], str(path)]}, bodies, False))
        spec["poses"] = [pose] + [[pose[0], pose[1], pose[2] - 50. - .3 * i, *pose[3:]]
                                  for i in range(bodies - 1)]
        pin_payload = {**pins, "instances": spec["instances"],
                       "cargo_shapes": spec["cargo_shapes"]}
        if not allow_unregistered or bodies <= 6:
            spec["staged_kernels"] = registered_kernels(spec)
            pin_payload["kernels"] = spec["staged_kernels"]
        pin = sha256(json.dumps(pin_payload, sort_keys=True).encode()).hexdigest()
    else:
        if bodies is None:
            spec["until_saturation"] = True
        pin = sha256(json.dumps(pins, sort_keys=True).encode()).hexdigest()
    spec.update(world_from_container=np.linalg.inv(frame).tolist(),
                case="pickup-support", steps=12000//ms, release=pose, uld=[*info["uld"],str(path)],
                sha256=pins, candidate_sha256=pin, parent_sha256=info["candidate_sha256"],
                n02_sha256=RELEASE, floor_path=str(path))
    return spec, kernels, deck


def mesh_vertices(path, pin):
    raw = Path(path).read_bytes()
    require(sha256(raw).hexdigest() == pin, "changed support mesh")
    count = int.from_bytes(raw[80:84], "little")
    triangles = np.ndarray((count, 3, 3), dtype="<f4", buffer=raw, offset=96, strides=(50,12,4))
    return np.unique(triangles.reshape(-1, 3), axis=0).astype(float)


def support_geometry(points, deck, states, start):
    from scipy.spatial import ConvexHull

    top = deck[:,2].max()
    footprint = ConvexHull(deck[deck[:,2] == top, :2])
    poses = Rotation.from_quat(states[:,3:7]).as_matrix()
    heights = states[:,2] - top
    gap = (poses[:,2,:] @ points.T).min(axis=1) + heights
    for a, b, c in footprint.equations:
        axis = a*poses[:,0,:] + b*poses[:,1,:]
        outside = (axis @ points.T).max(axis=1) + a*states[:,0] + b*states[:,1] + c
        require(np.isfinite(outside).all(), "invalid footprint")
        if np.any(outside > 0):
            return dict(passed=False, reason="left deck footprint")

    # A support plane is stable only when the normal projection of the COM lies on its facet.
    hull = ConvexHull(points)
    for i in np.argsort(hull.equations[:,2]):
        normal = hull.equations[i,:3]
        height = -hull.equations[i,3]
        if normal[2] >= 0:
            raise ValueError("no lower support face")
        polygon = points[np.abs(points @ normal - height) < 1e-10]
        edges = ConvexHull(polygon[:,:2]).equations
        if np.all(edges[:,:2] @ (height * normal[:2]) + edges[:,2] <= 1e-12):
            break
    error = float(np.max(np.abs(heights[start:] - height)))
    return dict(passed=bool(gap.min() >= -.0004 and gap[start:].max() <= .0004 and error <= .001),
                min_gap_m=gap.min(), max_settled_gap_m=gap[start:].max(),
                equilibrium_height_m=height, max_height_error_m=error)


def score(out, spec, kernels):
    runtime = load(out/"runtime.json")
    require(runtime["loaded"] == spec["sha256"] and runtime["kernels"] == kernels
            and runtime["candidate_sha256"] == spec["candidate_sha256"]
            and runtime["hardware"] == "NVIDIA GeForce RTX 5090"
            and runtime["newton"] == "1.6.1" and runtime["warp"] == "1.17.0", "wrong worker")
    states = np.fromfile(out/"steps.bin", "<f4").reshape(-1, 14).astype(float)
    raw = np.fromfile(out/"contacts.bin", "<f4").reshape(-1, 19).astype(float)
    require(len(states) == spec["steps"] + 1 and np.array_equal(
        states[0,:7], np.asarray(spec["release"], dtype=np.float32)), "wrong initial state or length")
    ids = intervals(states, raw, spec["contact_max"])
    require(len(ids) and np.all(raw[:,0] == 0) and np.all(raw[:,1] == len(spec["uld"])),
            "unexpected support or contact order")
    physics = dict(spec, shape_receipt=runtime["shape_receipt"],
                   gravity_m_s2=[0.,0.,spec["gravity_m_s2"]])
    residuals = balance(physics, states, raw)
    z_force = np.bincount(ids, weights=raw[:,15], minlength=spec["steps"])
    settled = states[round(5/spec["dt"]):]
    force = z_force[round(8/spec["dt"]):].mean()
    z = settled[:,2] - spec["release"][2]
    tilt = np.max(np.abs(Rotation.from_quat(settled[:,3:7]).as_euler("xyz",degrees=True)[:,:2]))
    drift = np.linalg.norm(settled[:,:2]-spec["release"][:2], axis=1).max()
    reverse = int(np.count_nonzero(raw[:,15] < -1e-6))
    bag, deck = (mesh_vertices(path, spec["sha256"][path])
                 for path in (spec["cargo"], spec["floor_path"]))
    geometry = support_geometry(bag, deck, states, round(5/spec["dt"]))
    passed = (residuals["passed"] and not reverse and abs(force-78.4)<=1
              and tilt<=1 and drift<=.025 and geometry["passed"])
    return dict(passed=bool(passed), steps=spec["steps"], balance=residuals, geometry=geometry,
                support_N=force, downward_rows=reverse, tilt_deg=tilt, drift_m=drift,
                height_delta_m=[z.min(), z.max()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("assets", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--ms", type=int, choices=(5,10), required=True)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True)
    spec, kernels = prepare(args.assets, out, args.ms)
    (out/"inputs.json").write_text(json.dumps(spec, indent=2))
    (out/"manifest.json").write_text(json.dumps(spec, indent=2))
    with (out/"worker.log").open("x") as log:
        subprocess.run([PYTHON, "-I", Path(__file__).with_name("entry_backend.py"), out],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    result = score(out, spec, kernels)
    (out/"report.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    spec.update(outcome="SUPPORT_CAPTURED", exit_code=0)
    (out/"manifest.json").write_text(json.dumps(spec, indent=2))
    print(json.dumps(result))


if __name__ == "__main__":
    main()
