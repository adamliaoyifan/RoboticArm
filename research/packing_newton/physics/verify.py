"""Installed-wheel N3 functional acceptance and per-world replay evidence."""

from dataclasses import asdict
import hashlib
from pathlib import Path
from time import perf_counter

import numpy as np

from ..device import Rejection, probe
from .actions import FIXTURES_SHA256, HZ, STEPS, Action, angle_deg, load_actions, rotation
from .judge import ROUNDING_M, compare, score
from .release import FACE_NAMES, GAP_M, HULL_MARGIN_M, ITERATIONS, ReleaseBatch, Trace


def _copy_input(source: Path, dest: Path, report: dict):
    # Snapshot only the consumed C2 boundary. The frozen hash and receipt are
    # checked against this copy, so a later source edit cannot change the run.
    dest.mkdir()
    report["inputs"] = {}
    leaves = ["result.json", *(f"F{i}/reconstruction.json" for i in range(4))]
    for path in (source, *(source.parent / leaf for leaf in leaves)):
        name = "input.json" if path == source else str(path.relative_to(source.parent))
        raw = path.read_bytes()
        target = dest / name
        target.parent.mkdir(exist_ok=True)
        target.write_bytes(raw)
        report["inputs"][name] = hashlib.sha256(raw).hexdigest()
        if name == "input.json" and report["inputs"][name] != FIXTURES_SHA256:
            raise Rejection("manifest_mismatch", "expected the pinned C2 offline input.json")
    return load_actions(dest / "input.json")


def _save_colliders(path: Path, batch: ReleaseBatch, actions):
    fields = ("body_world", "body_mass", "body_inertia", "body_com",
              "shape_world", "shape_type", "shape_transform", "shape_body", "shape_scale",
              "shape_margin", "shape_gap", "shape_material_mu", "gravity")
    np.savez_compressed(path, **{k: getattr(batch.model, k).numpy() for k in fields})
    with np.load(path, allow_pickle=False) as model:
        for world, action in enumerate(actions):
            shapes = model["shape_transform"][model["shape_world"] == world]
            faces = shapes[:len(FACE_NAMES)]
            normals = rotation(faces[:, 3:])[:, :, 2]
            planes = np.column_stack((normals, -np.sum(normals * faces[:, :3], axis=1)))
            if not np.allclose(planes, action.hull.planes, atol=ROUNDING_M, rtol=0):
                raise Rejection("collider_mismatch", action.layout)
    return {"file": path.name, "bytes": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def _expected(action: Action, outcome: dict) -> bool:
    if not outcome["settled"] or "outside_hull" in outcome["failures"]:
        return False
    match action.expected:
        case "stable_floor":
            return outcome["success"] and outcome["supporters"] == ["floor"]
        case "stable_stack":
            return outcome["success"] and outcome["supporters"] == [0, 1]
        case "stable_floor_next_open" | "stable_floor_next_blocked":
            return (outcome["success"] and outcome["supporters"] == ["floor"]
                    and outcome["next_open"] == (action.expected == "stable_floor_next_open"))
        case "target_failure_drop_ge_50mm":
            return "target" in outcome["failures"] and outcome["drop_m"] >= .05
        case "neighbour_failure_shift_gt_10mm":
            first = len(FACE_NAMES)
            return ("neighbour" in outcome["failures"] and outcome["old_final_shift_m"][0] > .01
                    and [first, first + 1] in outcome["contact_pairs"])
        case _:
            raise Rejection("unknown_fixture", action.expected)


def save_trace(path: Path, action: Action, trace: Trace):
    start = perf_counter()
    tool, attached, velocity = action.attachment()
    np.savez_compressed(path, tool_container=tool, attached=attached, release_velocity_container=velocity,
                        poses=trace.poses, speeds=trace.speeds, contacts=trace.contacts)
    with np.load(path, allow_pickle=False) as saved:
        for key, expected in (("poses", trace.poses), ("speeds", trace.speeds),
                              ("contacts", trace.contacts), ("attached", attached),
                              ("tool_container", tool), ("release_velocity_container", velocity)):
            if not np.array_equal(expected, saved[key], equal_nan=True):
                raise Rejection("trace_readback", str(path))
    return {"file": path.name, "bytes": path.stat().st_size, "write_read_s": perf_counter() - start,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def _drift(reference, actual, displacement):
    # Removing the injected translation checks every step, including the release boundary.
    delta = actual.poses[..., :3] - reference.poses[..., :3] - (displacement, 0., 0.)
    center = float(np.linalg.norm(delta, axis=-1).max())
    angle = float(angle_deg(actual.poses[..., 3:], reference.poses[..., 3:]).max())
    same = np.array_equal(reference.contacts.any(axis=0), actual.contacts.any(axis=0))
    return {"max_center_m": center, "max_angle_deg": angle, "same_contacts": same,
            "passed": center <= .001 and angle <= .1 and same}


def verify_n3(args, report):
    report.update(scope="N3 synthetic U/L", site_status="not_evaluated", stage="C2",
                  capture_complete=False, replay_possible=False, seed=None)
    actions = _copy_input(args.manifest, args.out / "restore", report)
    report["replay_possible"] = True
    report["stage"] = "device"
    report["runtime"] = probe("cuda:0")
    report.update(backend="newton.solvers.SolverXPBD", iterations=ITERATIONS, dt_s=1/HZ, steps=STEPS,
                  coordinate_frame="container_link", hull=asdict(actions[0].hull),
                  hull_margin_m=HULL_MARGIN_M, hull_rounding_m=ROUNDING_M, detection_gap_m=GAP_M,
                  gravity_m_s2=-9.81, wall_friction=1., rigid_contact_relaxation=.8,
                  restitution=False, clock="perf_counter", attachment="ideal", cases=[], batches=[])
    baseline = {}

    def run(label, batch, ordered):
        report["stage"] = label
        traces = batch.run(ordered)
        reused = label in ("perturbed", "restored")
        report["batches"].append({"id": label, "worlds": len(ordered), **batch.timings,
                                  "init_s": 0. if reused else batch.timings["init_s"]})
        pending = []
        # Persist every world before judging. A bad first world cannot discard its siblings.
        for w, (action, trace) in enumerate(zip(ordered, traces, strict=True)):
            key = f"{action.layout}-{action.name}"
            path = args.out / f"{label}-{key}.npz"
            entry = {"batch": label, "world": w, "action": key, "expected": action.expected,
                     "release_s": action.tool_path[-1].t_s, "boxes": list(map(asdict, action.boxes)),
                     "shapes": [*FACE_NAMES, *(b.name for b in action.boxes)],
                     "trace": save_trace(path, action, trace), "passed": False}
            report["cases"].append(entry)
            pending.append((action, trace, entry))
        for action, trace, entry in pending:
            key = entry["action"]
            try:
                outcome = score(action, trace)
            except ValueError as error:
                entry["failure"] = str(error)
                continue
            entry["outcome"] = outcome
            if label.startswith("single"):
                baseline[key] = trace
            elif key not in baseline:
                entry["failure"] = "invalid single-world reference"
                continue
            elif label == "perturbed":
                shift = .015 if action.layout == "F0" else 0.
                entry["offset_x_m"] = shift
                entry["comparison"] = _drift(baseline[key], trace, shift)
            else:
                entry["comparison"] = compare(baseline[key], trace)
            entry["passed"] = _expected(action, outcome) and entry.get("comparison", {}).get("passed", True)

    report["stage"] = "model"
    for index, action in enumerate(actions):
        run(f"single-{index}", ReleaseBatch([action]), [action])
    batch = ReleaseBatch(actions)
    report["stage"] = "colliders"
    report["colliders"] = _save_colliders(args.out / "colliders.npz", batch, actions)
    run("mixed", batch, actions)
    run("perturbed", batch, (actions[0].shifted(.015, 0.), *actions[1:]))
    run("restored", batch, actions)
    run("reversed", ReleaseBatch(actions[::-1]), actions[::-1])
    report["capture_complete"] = True
    for case in report["cases"]:
        if not case["passed"]:
            report["stage"] = case["batch"]
            raise Rejection("release_check", case["action"])
    report["stage"] = "complete"
