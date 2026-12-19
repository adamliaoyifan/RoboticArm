"""Replay the recorded E03 point windows and a synthetic two-box pickup."""

import argparse
from copy import copy
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import time

import numpy as np

from .eof_fit import Correction, project, region
from ..depth_deprojection import deproject_stride
from ..dynamic_top_surface import estimate_dynamic_top_surface
from ..pickup_floor import PickupFloorSession, pickup_floor_cells
from ..semantic_point_filter import CameraIntrinsics
from ..suction_height_map import build_height_map
from ..suction_top_domain import build_top_domain
from ..top_support_estimator import TopSupportConfig, compose_box_geometry, estimate_top_surface


def recorded(source, out, split, base_from_station):
    model = json.loads((source / "observability.json").read_text())["models"]["scale_full"]
    correction = Correction(np.array(model["rotation"]), np.array(model["translation"]), model["gain"])
    identity = split["profile"] + ":" + sha256(json.dumps(model, sort_keys=True).encode()).hexdigest()
    config = TopSupportConfig()
    session = PickupFloorSession()
    frames = (source.parent / "E01/frames.jsonl").read_bytes()
    if sha256(frames).hexdigest() != split["frames_sha256"]:
        raise ValueError("E01 frame index changed")
    admitted = {}
    for row in map(json.loads, frames.splitlines()):
        if row["sensor"] == "depth" and not row["reason"]:
            admitted.setdefault(row["window"], []).append(row["stamp_ns"])
    results = {}
    for index in [split["floor"], *split["pickup"]]:
        path = source / f"input{index}.npz"
        with np.load(path) as archive:
            data = dict(archive)
        stamps = [int(data["stamps"][0]), int(data["stamps"][-1])]
        if not np.array_equal(data["stamps"], sorted(admitted[index])):
            raise ValueError(f"unexpected acquisition window {index}")
        points = project(data, correction)
        # This annotation supplies the cargo cloud only. The floor sees all points.
        top = estimate_top_surface(region(points, split["bounds_m"]["case"]), None)
        if top is None:
            raise ValueError(f"missing measured lid in {index}")
        top.frame = split["frame"]
        cells = pickup_floor_cells(points, top, config, base_from_station)
        # Each historical view challenges exactly the same immutable reference.
        trial = session if index == split["floor"] else copy(session)
        start = time.perf_counter()
        try:
            support = trial.support(points, top, stamp_ns=stamps[-1], identity=identity,
                                    config=config, base_from_station=base_from_station)
            reason = support.reason
            height = compose_box_geometry(top, support).height
        except ValueError as exc:
            reason, height = str(exc), None
        elapsed = time.perf_counter() - start
        np.savez_compressed(out / f"cells{index}.npz", cells_base=cells, stamps=data["stamps"])
        if session.reference is None:
            raise ValueError(f"no reference at {index}: {reason}")
        errors = session.reference.residuals_m(cells)
        median, p95 = np.percentile(errors * 1000, [50, 95]) if len(errors) else (None, None)
        results[index] = dict(
            stamps_ns=stamps, source_sha256=sha256(path.read_bytes()).hexdigest(),
            cells=len(cells), median_mm=median, p95_mm=p95, reason=reason,
            status="not_evaluated" if len(cells) < 1000 else (
                "passed" if reason == "ok" and median <= 5 and p95 <= 10 else "failed"),
            support_elapsed_s=elapsed, height_m=height, top_xy=top.center_xy.tolist(),
            top_z=top.top_z, top_wd=[top.width, top.depth], yaw=top.yaw,
            fit_count=trial.fit_count, issue_count=trial.issue_count,
        )
    return dict(model=model, identity=identity, reference=asdict(session.reference),
                reference_sha256=session.reference.sha256, windows=results)


def synthetic(split, out):
    """Ray cast the two specified heights with the measured 1345 camera and intrinsics."""
    K = split["K"]
    camera = CameraIntrinsics(K[0], K[4], K[2], K[5], 640, 360)
    pose = np.array(split["synthetic_views"][str(split["floor"])])
    x, y = pose[:2, 3]
    rows, cols = np.indices((camera.height, camera.width))
    rays = np.stack([(cols - camera.cx) / camera.fx, (rows - camera.cy) / camera.fy,
                     np.ones_like(rows)], axis=-1) @ pose[:3, :3].T
    floor_depth = -pose[2, 3] / rays[:, :, 2]
    rng = np.random.default_rng(0)
    session = PickupFloorSession()
    boxes = []
    for arrival, height in enumerate((.21, .26), 1):
        lid_depth = (height - pose[2, 3]) / rays[:, :, 2]
        lid = pose[:3, 3] + rays * lid_depth[:, :, None]
        mask = (abs(lid[:, :, 0] - x) <= .25) & (abs(lid[:, :, 1] - y) <= .175)
        depth = np.where(mask, lid_depth, floor_depth)
        depth = np.rint(depth * 1000 + rng.normal(0, 2, depth.shape)).astype(np.uint16)
        depth[rng.random(depth.shape) < .10] = 0
        stamp_ns = arrival * 10**9
        np.savez_compressed(out / f"arrival{arrival}.npz", depth_mm=depth, mask=mask,
                            stamp_ns=stamp_ns, optical_to_world=pose, K=K)
        top = estimate_dynamic_top_surface(depth, mask, camera, pose, stamp=arrival,
                                           instance_region=mask)
        if top.reason != "ok":
            raise ValueError(top.reason)
        optical, _ = deproject_stride(depth, camera, stride=4)
        points = optical @ pose[:3, :3].T + pose[:3, 3]
        support = session.support(points, top, stamp_ns=stamp_ns, identity="synthetic",
                                  config=TopSupportConfig())
        box = compose_box_geometry(top, support)
        hmap = build_height_map(depth, camera, pose, top, mask)
        domain = build_top_domain(hmap, top, depth, mask, camera, pose,
                                  stamp=arrival, frame_id=top.frame)
        cells = domain.valid_cells
        np.savez_compressed(out / f"domain{arrival}.npz", cells=cells, origin=domain.origin_uv,
                            plane=domain.plane_offset_world_m, stamp=domain.stamp)
        boxes.append(dict(acquisition_ns=stamp_ns, size_m=[box.width, box.depth, box.height],
                          support_cells=int(cells.sum()), cells_sha256=sha256(cells.tobytes()).hexdigest(),
                          floor_sha256=session.reference.sha256))
    first, second = boxes
    delta_error_mm = abs(1000 * (second["size_m"][2] - first["size_m"][2]) - 50)
    passed = (session.issue_count == session.fit_count == 1 and delta_error_mm <= 10
              and first["acquisition_ns"] != second["acquisition_ns"]
              and first["cells_sha256"] != second["cells_sha256"]
              and all(row["support_cells"] > 0 for row in boxes))
    return dict(status="passed" if passed else "failed", boxes=boxes, seed=0,
                delta_error_mm=delta_error_mm, fit_count=session.fit_count,
                issue_count=session.issue_count)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True, help="parent of E01 and E03")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True)
    source = args.source / "E03"
    split = json.loads((source / "split.json").read_text())
    summary = json.loads((args.source / "E01/summary.json").read_text())
    if summary["frames_sha256"] != split["frames_sha256"] or summary["K"] != split["K"]:
        raise ValueError("E01 and E03 disagree")
    base_from_station = np.asarray(summary["T_base_container"])
    result = recorded(source, args.out, split, base_from_station)
    (args.out / "A.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    boxes = synthetic(split, args.out)
    (args.out / "S.json").write_text(json.dumps(boxes, indent=2, allow_nan=False))
    if result["windows"][1383]["status"] != "passed" or boxes["status"] != "passed":
        raise SystemExit("E04 regression failed")


if __name__ == "__main__":
    main()
