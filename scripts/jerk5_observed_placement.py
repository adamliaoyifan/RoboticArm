#!/usr/bin/env python3
"""Ask the placement solver where one catalog standard box can land.

The jerk5_inside capture saved column states and occupied tops, not the
full voxel volume. Non-occupied columns stay unknown. The solver may still
land on the container floor prior where the footprint does not cover an
occupied top. This does not start Gazebo and does not apply the later
Livox residual extrinsic.
"""
import json
import os

import numpy as np

from luggage_packing.placement_solver import solve_placement

OCC = (
    "/home/adamliao/work/elfin_humble_ws/docs/status/evidence/"
    "teleop_jerk/20261209/jerk5_inside/occ.npz")
GEOMETRY = (
    "/home/adamliao/work/elfin_humble_ws/docs/status/evidence/"
    "teleop_jerk/20261209/jerk5_inside/map_owner/"
    "0f5645ae68a48894d6c92a4869907374544c020ccb0635cd3352bdf2e52842c3/"
    "geometry.yaml")
# Catalog id "standard": length, width, height in metres.
STANDARD_BOX = [0.70, 0.45, 0.28]


def _bounds_from_geometry(geometry):
    floor_z = float(geometry["floor_z"])
    ceiling_z = float(geometry["ceiling_z"])
    inner_len = float(geometry["length"] if "length" in geometry else geometry["inner_length"])
    inner_wid = float(geometry["width"] if "width" in geometry else geometry["inner_width"])
    inner_size = [inner_len, inner_wid, ceiling_z - floor_z]
    return floor_z, ceiling_z, inner_size


def surface_from_columns(column, top_z, geometry):
    floor_z, _ceiling_z, inner_size = _bounds_from_geometry(geometry)
    ny, nx = column.shape
    if (nx, ny) != (149, 197):
        raise ValueError("unexpected column shape %s" % (column.shape,))
    height = [[0.0] * ny for _ in range(nx)]
    state = [["unknown"] * ny for _ in range(nx)]
    confidence = [["none"] * ny for _ in range(nx)]
    occupied = 0
    for iy in range(ny):
        for ix in range(nx):
            if int(column[iy, ix]) != 3 or not np.isfinite(top_z[iy, ix]):
                continue
            height[ix][iy] = float(top_z[iy, ix]) - floor_z
            state[ix][iy] = "occupied"
            confidence[ix][iy] = "sensor"
            occupied += 1
    return {
        "resolution": 0.01,
        "nx": nx,
        "ny": ny,
        "origin_local": [-0.5 * inner_size[0], -0.5 * inner_size[1]],
        "inner_size": list(inner_size),
        "floor_z": 0.0,
        "center_base": [0.0, 0.0, floor_z + 0.5 * inner_size[2]],
        "yaw": 0.0,
        "height": height,
        "state": state,
        "confidence": confidence,
        "geometry_descriptor": geometry,
        "map_revision": 626,
        "occupied_columns": occupied,
    }, occupied


def main(argv=None):
    import argparse
    import yaml
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out",
        default=os.path.join(os.path.dirname(OCC), "standard_placement.json"),
        help="Output JSON path (defaults to standard_placement.json next to OCC).",
    )
    args = parser.parse_args(argv)
    archive = np.load(OCC)
    geometry = json.loads(yaml.safe_load(open(GEOMETRY))["descriptor_json"])
    surface, occupied = surface_from_columns(
        archive["column"], archive["top_z"], geometry)
    result = solve_placement(
        surface, STANDARD_BOX, allowed_yaws=[0.0, 1.5708])
    selected = result.get("selected")
    brief = {
        "box_id": "standard",
        "box_size_m": STANDARD_BOX,
        "occupied_columns": occupied,
        "unknown_columns": int(surface["nx"] * surface["ny"] - occupied),
        "success": bool(result.get("success")),
        "reason_code": result.get("reason_code"),
        "message": result.get("message"),
        "feasible": None if selected is None else {
            "center_container_m": selected.get("center_container"),
            "yaw": selected.get("yaw"),
            "support_source": selected.get("support_source"),
            "support_layer_z": selected.get("support_layer_z"),
            "depth_m": selected.get("depth_m"),
            "reason": selected.get("reason"),
        },
        "reject_histogram": result.get("reject_histogram"),
        "capacity_feasible_count": result.get("capacity_feasible_count"),
        "n_candidates": len(result.get("candidates") or []),
    }
    out = args.out
    with open(out, "w", encoding="utf-8") as handle:
        json.dump(brief, handle, indent=2)
    print(json.dumps(brief, indent=2))
    return 0 if brief["success"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
