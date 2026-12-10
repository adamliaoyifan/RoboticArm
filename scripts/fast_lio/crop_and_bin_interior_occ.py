#!/usr/bin/env python3
"""Classify a FAST-LIO2 cloud into ULD interior/shell and bin an occupied surface grid.

All container geometry (floor_z_container, ceiling_z_container, inner/outer
dimensions, chamfer, and world->container_link transform) is read dynamically
from the selected scene_tf YAML via luggage_description.scene_tf_config_utils.
No 2.01 / 1.48 ceiling constant is hardcoded.

Note on semantics: this produces an occupied/unknown surface grid only
(has_free_space=false). Placement free-space admission remains owned by the
ray-casting uld_occ_observer.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

REPO_ROOT = Path(__file__).resolve().parents[2]
for rel in ("src/luggage_description", "src/luggage_perception", "src/luggage_planning"):
    p = str(REPO_ROOT / rel)
    if p not in sys.path:
        sys.path.insert(0, p)

from luggage_description.container_geometry import descriptor_from_scene_config  # noqa: E402
from luggage_description.scene_tf_config_utils import (  # noqa: E402
    container_inner_ceiling_z,
    container_inner_chamfer,
    container_inner_floor_z,
    container_outer_dimensions,
    container_usable_dimensions,
    load_scene_tf_config,
    world_transform,
)

DEFAULT_SCENE_TF = REPO_ROOT / "src" / "luggage_description" / "config" / "scene_tf_site_20261210.yaml"


def _rpy_matrix(rpy) -> np.ndarray:
    return Rotation.from_euler("xyz", rpy).as_matrix()


def _transform_matrix(xyz, rpy) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = _rpy_matrix(rpy)
    mat[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return mat


def load_pcd_xyz(path: Path) -> np.ndarray:
    """Read ASCII or binary PCD file and return Nx3 float64 XYZ array."""
    raw = path.read_bytes()
    header_end = raw.find(b"\nDATA ")
    if header_end < 0:
        raise ValueError(f"Missing DATA line in PCD: {path}")
    line_end = raw.find(b"\n", header_end + 1)
    header_lines = raw[:line_end].decode("ascii").splitlines()
    payload = raw[line_end + 1 :]

    fields = []
    sizes = []
    types = []
    counts = []
    points = 0
    data_mode = ""
    for line in header_lines:
        parts = line.strip().split()
        if not parts or parts[0].startswith("#"):
            continue
        key = parts[0].upper()
        if key == "FIELDS":
            fields = parts[1:]
        elif key == "SIZE":
            sizes = [int(v) for v in parts[1:]]
        elif key == "TYPE":
            types = parts[1:]
        elif key == "COUNT":
            counts = [int(v) for v in parts[1:]]
        elif key == "POINTS":
            points = int(parts[1])
        elif key == "DATA":
            data_mode = parts[1].lower()

    if not counts:
        counts = [1] * len(fields)
    if data_mode == "ascii":
        arr = np.loadtxt(payload.decode("ascii").splitlines(), dtype=np.float64)
        if arr.ndim == 1:
            arr = arr[None, :]
        ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
        return arr[:, [ix, iy, iz]]

    if data_mode != "binary":
        raise ValueError(f"Unsupported PCD DATA mode {data_mode!r} in {path}")

    dtype_fields = []
    offset = 0
    type_map = {
        ("F", 4): "<f4",
        ("F", 8): "<f8",
        ("I", 1): "<i1",
        ("I", 2): "<i2",
        ("I", 4): "<i4",
        ("U", 1): "<u1",
        ("U", 2): "<u2",
        ("U", 4): "<u4",
    }
    for name, sz, tp, cnt in zip(fields, sizes, types, counts):
        np_t = type_map[(tp.upper(), sz)]
        if cnt == 1:
            dtype_fields.append((name, np_t))
        else:
            dtype_fields.append((name, np_t, (cnt,)))
        offset += sz * cnt
    rec = np.frombuffer(payload, dtype=np.dtype(dtype_fields), count=points)
    return np.column_stack([rec["x"], rec["y"], rec["z"]]).astype(np.float64)


def camera_init_to_container_matrix(bag_path: Path, scene_tf_path: Path) -> tuple[np.ndarray, dict]:
    """Anchor FAST-LIO camera_init (first lidar frame) into container_link using Route E FK."""
    from luggage_perception.eval.bag_mcap_source import iter_bag_messages
    from luggage_planning.motion.offline_ik import JOINTS, load_urdf

    first_lidar_ns = None
    first_joint_ns = None
    first_joint_q = None
    for rec in iter_bag_messages(str(bag_path), topics=["/livox/lidar", "/joint_states"]):
        if rec.topic == "/livox/lidar" and first_lidar_ns is None:
            first_lidar_ns = rec.header_stamp_ns
        elif rec.topic == "/joint_states" and first_lidar_ns is not None:
            msg = rec.message
            idx = {name: i for i, name in enumerate(msg.name)}
            if all(name in idx for name in JOINTS):
                first_joint_ns = rec.header_stamp_ns
                first_joint_q = [float(msg.position[idx[name]]) for name in JOINTS]
                break
    if first_lidar_ns is None or first_joint_q is None:
        raise RuntimeError(f"Could not anchor camera_init from {bag_path}")

    scene_cfg = load_scene_tf_config(str(scene_tf_path))
    urdf = load_urdf(scene_tf_config=str(scene_tf_path))
    world_livox = urdf.tcp(first_joint_q, urdf.path_to("livox_frame"))
    c_xyz, c_rpy = world_transform(scene_cfg, "container_link")
    world_container = _transform_matrix(c_xyz, c_rpy)
    container_livox = np.linalg.inv(world_container) @ world_livox
    meta = {
        "anchor_bag": str(bag_path),
        "first_lidar_stamp_ns": int(first_lidar_ns),
        "first_joint_stamp_ns": int(first_joint_ns),
        "joint_lag_ms": round((first_joint_ns - first_lidar_ns) * 1e-6, 3),
        "urdf_source": "active_route_e_urdf_with_scene_tf",
    }
    return container_livox, meta


def classify_and_bin(
    pts_container: np.ndarray,
    scene_cfg: dict,
    resolution_m: float,
    shell_expand_m: float = 0.08,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict]:
    t0 = time.perf_counter()
    finite = np.isfinite(pts_container).all(axis=1)
    pts = pts_container[finite]

    inner_len, inner_wid, usable_height = container_usable_dimensions(scene_cfg)
    floor_z = float(container_inner_floor_z(scene_cfg))
    ceiling_z = float(container_inner_ceiling_z(scene_cfg))
    outer_len, outer_wid, outer_h = container_outer_dimensions(scene_cfg)
    chamfer = container_inner_chamfer(scene_cfg)
    desc = descriptor_from_scene_config(scene_cfg)

    hx = 0.5 * inner_len
    hy = 0.5 * inner_wid
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]

    in_xy_z = (x >= -hx) & (x <= hx) & (y >= -hy) & (y <= hy) & (z >= floor_z) & (z <= ceiling_z)
    if chamfer is not None:
        floor_y = float(chamfer["floor_y"])
        wall_y = float(chamfer["wall_y"])
        wall_z = float(chamfer["wall_z"])
        slope = (wall_y - floor_y) / (wall_z - floor_z)
        intercept = floor_y - slope * floor_z
        y_lim = np.where(z >= wall_z, hy, np.minimum(hy, slope * z + intercept))
        if chamfer.get("side", "positive_y") == "positive_y":
            in_chamfer = y <= y_lim
        else:
            in_chamfer = y >= -y_lim
        inside_mask = in_xy_z & in_chamfer
    else:
        inside_mask = in_xy_z

    t_classify = time.perf_counter()

    ohx = 0.5 * outer_len + shell_expand_m
    ohy = 0.5 * outer_wid + shell_expand_m
    in_outer = (
        (x >= -ohx)
        & (x <= ohx)
        & (y >= -ohy)
        & (y <= ohy)
        & (z >= -shell_expand_m)
        & (z <= outer_h + shell_expand_m)
    )
    shell_mask = (~inside_mask) & in_outer

    interior = pts[inside_mask]
    shell = pts[shell_mask]

    nx = int(round(inner_len / resolution_m))
    ny = int(round(inner_wid / resolution_m))
    nz = int(round(usable_height / resolution_m))
    origin = np.array([-hx, -hy, floor_z], dtype=np.float64)

    occ = np.zeros((nx, ny, nz), dtype=np.uint8)
    top_z = np.full((ny, nx), np.nan, dtype=np.float32)

    if interior.shape[0] > 0:
        ix = np.floor((interior[:, 0] - origin[0]) / resolution_m).astype(np.int32)
        iy = np.floor((interior[:, 1] - origin[1]) / resolution_m).astype(np.int32)
        iz = np.floor((interior[:, 2] - origin[2]) / resolution_m).astype(np.int32)
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny) & (iz >= 0) & (iz < nz)
        ix, iy, iz = ix[ok], iy[ok], iz[ok]
        occ[ix, iy, iz] = 1
        top_work = np.full((ny, nx), -np.inf, dtype=np.float32)
        np.maximum.at(top_work, (iy, ix), interior[ok, 2].astype(np.float32))
        has_hit = np.isfinite(top_work) & (top_work > -1e8)
        top_z[has_hit] = top_work[has_hit]

    t_bin = time.perf_counter()

    col_occ = occ.any(axis=2)
    occupied_cols = int(col_occ.sum())
    total_cols = int(nx * ny)
    valid_tops = top_z[np.isfinite(top_z)]
    stats = {
        "frame": "container_link",
        "has_free_space": False,
        "resolution_m": float(resolution_m),
        "origin_container": origin.tolist(),
        "grid_shape_xyz": [nx, ny, nz],
        "floor_z_container": floor_z,
        "ceiling_z_container": ceiling_z,
        "inner_size": [float(inner_len), float(inner_wid), float(usable_height)],
        "geometry_hash": desc.geometry_hash,
        "input_points": int(pts.shape[0]),
        "interior_points": int(interior.shape[0]),
        "shell_points": int(shell.shape[0]),
        "external_points": int(pts.shape[0] - interior.shape[0] - shell.shape[0]),
        "occupied_voxels": int(occ.sum()),
        "total_voxels": int(nx * ny * nz),
        "occupied_columns": occupied_cols,
        "unknown_columns": int(total_cols - occupied_cols),
        "total_columns": total_cols,
        "top_z_p50_container": float(np.percentile(valid_tops, 50)) if valid_tops.size else None,
        "top_z_p95_container": float(np.percentile(valid_tops, 95)) if valid_tops.size else None,
        "top_z_max_container": float(valid_tops.max()) if valid_tops.size else None,
        "above_2_01_interior_points": int((interior[:, 2] > 2.01).sum()) if interior.shape[0] else 0,
        "classify_ms": round((t_classify - t0) * 1e3, 3),
        "bin_ms": round((t_bin - t_classify) * 1e3, 3),
    }
    return occ, top_z, interior, stats


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", required=True, help="Input PCD file (FAST-LIO scans.pcd or container_link PCD).")
    parser.add_argument(
        "--input-frame",
        choices=("camera_init", "container_link"),
        default="camera_init",
        help="Coordinate frame of --pcd.",
    )
    parser.add_argument(
        "--bag",
        default="",
        help="Bag directory used to anchor camera_init -> container_link when --input-frame=camera_init.",
    )
    parser.add_argument(
        "--scene-tf",
        default=str(DEFAULT_SCENE_TF),
        help="Active scene_tf YAML (default: scene_tf_site_20261210.yaml, ceiling_z=2.117).",
    )
    parser.add_argument(
        "--resolution",
        type=float,
        default=0.01,
        help="Voxel resolution in metres (default: 0.01).",
    )
    parser.add_argument("--out-dir", required=True, help="Output directory for occ_grid_interior.npz and summary.json.")
    args = parser.parse_args()

    pcd_path = Path(args.pcd)
    scene_path = Path(args.scene_tf)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    scene_cfg = load_scene_tf_config(str(scene_path))
    pts = load_pcd_xyz(pcd_path)
    anchor_meta = None
    if args.input_frame == "camera_init":
        if not args.bag:
            raise SystemExit("--bag is required when --input-frame=camera_init")
        t_mat, anchor_meta = camera_init_to_container_matrix(Path(args.bag), scene_path)
        pts = (t_mat[:3, :3] @ pts.T).T + t_mat[:3, 3]

    occ, top_z, _interior, stats = classify_and_bin(pts, scene_cfg, args.resolution)
    stats["scene_tf"] = str(scene_path)
    stats["scene_tf_md5"] = hashlib.md5(scene_path.read_bytes()).hexdigest()
    stats["input_pcd"] = str(pcd_path)
    stats["input_frame"] = args.input_frame
    if anchor_meta is not None:
        stats["anchor"] = anchor_meta

    npz_path = out_dir / "occ_grid_interior.npz"
    np.savez_compressed(
        npz_path,
        occ=occ,
        top_z_container=top_z,
        origin_container=np.asarray(stats["origin_container"], dtype=np.float64),
        resolution_m=np.asarray(stats["resolution_m"], dtype=np.float64),
        floor_z_container=np.asarray(stats["floor_z_container"], dtype=np.float64),
        ceiling_z_container=np.asarray(stats["ceiling_z_container"], dtype=np.float64),
        inner_size=np.asarray(stats["inner_size"], dtype=np.float64),
    )
    summary_path = out_dir / "summary.json"
    summary_path.write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    main()
