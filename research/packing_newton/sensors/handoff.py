"""Read the N3 synthetic release boundary and exchange only measured rays with O."""

import hashlib
import io
import json
import sys
from pathlib import Path
from time import perf_counter

import numpy as np

from .render import FLOOR_X_MM, FLOOR_XY_MM, FLOOR_Y_MM, VIEWS, Frame, World, render_world, rotation


# Match N3's immutable C2 input without importing its CUDA-dependent package.
C2_SHA256 = "7bea8aa47bbf4bf44793d97bd3a3b16312eed1b8b975f80b5bd2df9299f53ab8"
N3_HZ = 240
N3_STEPS = 5 * N3_HZ
ACTIONS = ("F0-floor", "F1-channel", "F2-bridge", "F3-open", "F3-blocked")
SENSOR = {
    "schema": "packing.synthetic_lidar.v1",
    "parent_frame": "container_link",
    "rotation_xyzw": [0, 0, 0, 1],
    "views": [{"stamp_ns": stamp, "origin_container": list(origin)} for stamp, origin in VIEWS],
    "floor_lattice_mm": {"x": list(FLOOR_X_MM), "y": list(FLOOR_Y_MM)},
    "point_unit": "um",
    "device": "cpu",
    "clock": "synthetic",
}


def _sha(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def _world(case, poses, planes, colliders, fixture, index):
    action = ACTIONS[index]
    layout, name = action.split("-")
    spec = fixture["fixtures"][layout]
    command = next(a for a in spec["actions"] if a["id"] == name)
    boxes = case["boxes"]
    ids = [b["id"] for b in spec["old_boxes"]] + ["new"]
    if (case["passed"] is not True or case["world"] != index or case["action"] != action
            or case["release_s"] != command["tool_path"][-1]["t_s"]
            or case["outcome"]["settled"] is not True or case["outcome"]["success"] is not True
            or [b["name"] for b in boxes] != ids
            or poses.shape != (N3_STEPS + 1, len(ids), 7) or not np.isfinite(poses).all()):
        raise ValueError(f"invalid N3 mixed world {action}")
    # Check initial identities, including which of the two F3 releases was run.
    centers = [b["center_container"] for b in spec["old_boxes"]]
    offset = rotation(np.array(command["quaternion_xyzw_container"])) @ spec["tool_offset_body"]
    centers.append(command["tool_path"][-1]["center_container"] - offset)
    if not np.allclose(poses[0, :, :3], centers, rtol=0, atol=.0001):
        raise ValueError(f"N3 release identity mismatch {action}")

    # Verify the oriented collision planes of the measured N3 world, including
    # the chamfer. Render with N3's original double-precision plane values.
    mask = colliders["shape_world"] == index
    transforms = colliders["shape_transform"][mask].astype(float)
    faces = transforms[:len(planes)]
    normals = np.array([rotation(p[3:])[:, 2] for p in faces])
    actual = np.column_stack((normals, -np.sum(normals * faces[:, :3], axis=1)))
    dimensions = np.array([b["dimensions"] for b in boxes], dtype=float)
    if (len(transforms) != len(planes) + len(ids)
            or not np.allclose(planes, actual, atol=1e-6, rtol=0)
            or dimensions.shape != (len(ids), 3)
            or not np.allclose(dimensions, 2 * colliders["shape_scale"][mask][len(planes):],
                               atol=1e-6, rtol=0)):
        raise ValueError(f"N3 collider mismatch {action}")
    return World(action, planes.copy(), dimensions, poses[0, :-1].copy(), poses[-1].copy())


def _load_n3(result: Path, copy_to: Path | None = None):
    """Copy and parse the same bytes. No bag, future scans or ground-truth map."""
    hashes = {}

    def read(name, expected=None):
        path = result if name == "result.json" else result.parent / name
        raw = path.read_bytes()
        hashes[name] = _sha(raw)
        if expected is not None and expected != hashes[name]:
            raise ValueError(f"N3 hash mismatch {name}")
        if copy_to is not None:
            target = copy_to / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(raw)
        return raw

    def archive(name, receipt):
        if receipt["file"] != name:
            raise ValueError(f"unexpected N3 archive {name}")
        return np.load(io.BytesIO(read(name, receipt["sha256"])), allow_pickle=False)

    n3 = json.loads(read("result.json"))
    if (n3["scope"] != "N3 synthetic U/L" or n3["passed"] is not True
            or n3["stage"] != "complete" or n3["capture_complete"] is not True
            or n3["coordinate_frame"] != "container_link" or n3["steps"] != N3_STEPS
            or n3["dt_s"] != 1 / N3_HZ or n3["inputs"]["input.json"] != C2_SHA256):
        raise ValueError("expected complete synthetic N3 result")
    fixture = json.loads(read("restore/input.json", C2_SHA256))
    descriptor = fixture["scene"]["geometry_descriptor"]
    planes = np.array(n3["hull"]["planes"], dtype=float)
    if (n3["hull"]["geometry_hash"] != descriptor["geometry_hash"] or planes.shape != (7, 4)
            or not np.array_equal(planes[0], [0, 0, 1, -descriptor["floor_z"]])):
        raise ValueError("N3 hull identity mismatch")
    rows = [c for c in n3["cases"] if c["batch"] == "mixed" and c["action"] in ACTIONS]
    if tuple(c["action"] for c in rows) != ACTIONS:
        raise ValueError("incomplete or duplicate N3 action set")
    worlds = {}
    with archive("colliders.npz", n3["colliders"]) as colliders:
        for index, case in enumerate(rows):
            action = case["action"]
            with archive(f"mixed-{action}.npz", case["trace"]) as trace:
                worlds[action] = _world(case, trace["poses"], planes, colliders, fixture, index)
    return hashes, fixture, worlds


def _inputs(manifest):
    raw = manifest.read_bytes()
    spec = json.loads(raw)
    hashes, fixture, worlds = _load_n3(manifest.parent / "source/result.json")
    if spec["source"] != hashes or spec["sensor"] != SENSOR or set(spec["cases"]) != set(ACTIONS):
        raise ValueError("N4 input identity mismatch")
    return _sha(raw), spec["cases"], fixture, worlds


def read_fixture(manifest: Path) -> dict:
    """For the neutral scene and independent gauge model only. Never policy input."""
    return _inputs(manifest)[2]


def read_worlds(manifest: Path) -> dict[str, World]:
    """For sensor generation only. No policy or map initialization from poses."""
    return _inputs(manifest)[3]


def _summary(frames):
    records = []
    for frame, (stamp, origin) in zip(frames, VIEWS, strict=True):
        points, flags = frame.points_um, frame.structure_terminal
        if (frame.stamp_ns != stamp or frame.origin_container != origin
                or points.dtype != np.int32 or points.shape != (len(FLOOR_XY_MM), 3)
                or flags.dtype != np.uint8 or flags.shape != (len(points),) or np.any(flags > 1)):
            raise ValueError("invalid N4 frame, stamp or transform")
        records.append({"stamp_ns": stamp, "origin_container": list(origin),
                        "hits": len(points), "rejected": len(FLOOR_XY_MM) - len(points),
                        "structure": int(flags.sum()), "cargo": int((flags == 0).sum()),
                        "points_sha256": _sha(points.tobytes()), "terminal_sha256": _sha(flags.tobytes())})
    return records


def _save(out, action, frames):
    path = out / f"{action}.npz"
    np.savez_compressed(path, stamp_ns=[f.stamp_ns for f in frames],
                        origin_container=[f.origin_container for f in frames],
                        points_um=[f.points_um for f in frames],
                        structure_terminal=[f.structure_terminal for f in frames])
    return {"file": path.name, "sha256": _sha(path.read_bytes()), "frames": _summary(frames)}


def _read(path, record):
    raw = path.read_bytes()
    if record["file"] != path.name or record["sha256"] != _sha(raw):
        raise ValueError(f"N4 archive identity mismatch {path.name}")
    with np.load(io.BytesIO(raw), allow_pickle=False) as a:
        stamps, origins = a["stamp_ns"], a["origin_container"]
        if (stamps.shape != (len(VIEWS),) or stamps.dtype != np.int64
                or origins.shape != (len(VIEWS), 3) or origins.dtype != np.float64):
            raise ValueError(f"N4 time or transform shape mismatch {path.name}")
        frames = tuple(Frame(int(t), tuple(p.tolist()), xyz, flags)
                       for t, p, xyz, flags in zip(stamps, origins, a["points_um"],
                                                   a["structure_terminal"], strict=True))
    if _summary(frames) != record["frames"]:
        raise ValueError(f"N4 ray digest mismatch {path.name}")
    return frames


def export_reference(n3_result: Path, out: Path):
    """Humble export into a freshly created run directory."""
    if any(out.iterdir()):
        raise FileExistsError(out)
    hashes, _, worlds = _load_n3(n3_result, out / "source")
    cases = {key: _save(out, key, render_world(world)) for key, world in worlds.items()}
    if cases["F3-open"]["frames"][0] != cases["F3-blocked"]["frames"][0]:
        raise ValueError("different F3 pre-placement scans")
    spec = {"source": hashes, "sensor": SENSOR, "cases": cases}
    (out / "input.json").write_text(json.dumps(spec, indent=2) + "\n")


def verify_n4(args, report):
    """Installed CPU replay. Reverse the worlds, then restore from disk in original order."""
    report.update(scope="N4 synthetic rays", stage="source", backend="numpy", device="cpu",
                  site_status="not_evaluated", python=sys.version, numpy=np.__version__, cases={})
    digest, reference, _, worlds = _inputs(args.manifest)
    report["manifest_sha256"] = digest
    report["schedule"] = list(reversed(worlds))
    for action in report["schedule"]:
        report["stage"] = f"reversed/{action}"
        start = perf_counter()
        record = _save(args.out, action, render_world(worlds[action]))
        record["elapsed_s"] = perf_counter() - start
        report["cases"][action] = record
        _read(args.out / record["file"], record)
        if record["frames"] != reference[action]["frames"]:
            raise ValueError(f"N4 reversed ray mismatch {action}")
    report["restored"] = []
    for action, world in read_worlds(args.manifest).items():
        report["stage"] = f"restored/{action}"
        if _summary(render_world(world)) != report["cases"][action]["frames"]:
            raise ValueError(f"N4 restored ray mismatch {action}")
        report["restored"].append(action)
    report["stage"] = "complete"


def read_rays(manifest: Path, replay: Path | None = None) -> dict[str, tuple[Frame, ...]]:
    """Load exactly one schedule. A missing replay never falls back to reference rays."""
    digest, reference, _, _ = _inputs(manifest)
    root, cases = manifest.parent, reference
    if replay is not None:
        result = replay / "result.json" if replay.is_dir() else replay
        report = json.loads(result.read_bytes())
        root, cases = result.parent, report["cases"]
        if (report["scope"] != "N4 synthetic rays" or report["passed"] is not True
                or report["stage"] != "complete" or report["manifest_sha256"] != digest
                or tuple(report["schedule"]) != ACTIONS[::-1] or tuple(report["restored"]) != ACTIONS
                or set(cases) != set(ACTIONS)
                or any(cases[k]["frames"] != reference[k]["frames"] for k in ACTIONS)):
            raise ValueError("N4 replay identity mismatch")
    return {action: _read(root / f"{action}.npz", cases[action]) for action in ACTIONS}
