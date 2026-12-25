#!/usr/bin/env python3
"""Fit a container to the measured point cloud and export its CAD meshes."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from cargo_cad_model import build_cad_model, install_meshes, mesh_bounds  # noqa: E402
from cargo_io import CloudCompareBinError, load_point_cloud  # noqa: E402
from cargo_parametric_fit import fit_parametric_model, write_model_outputs  # noqa: E402
from cargo_preprocess import preprocess  # noqa: E402


def load_config(path: Path) -> dict:
    with path.open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _input_path(cfg: dict) -> Path:
    raw = cfg.get("input_cloud") or cfg.get("input_las")
    if not raw:
        raise KeyError("Config must set input_las or input_cloud")
    return Path(raw).expanduser()


def run(cfg: dict, only: str | None, output_dir: Path) -> int:
    output_dir.mkdir(parents=True, exist_ok=True)

    input_path = _input_path(cfg)
    if not input_path.exists():
        print(f"ERROR: input point cloud not found: {input_path}", file=sys.stderr)
        return 1
    try:
        xyz, rgb, _ = load_point_cloud(input_path)
    except CloudCompareBinError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    prep = preprocess(xyz, rgb, cfg["preprocess"], output_dir=output_dir)
    print("Preprocess stats:", prep.stats)
    if only == "preprocess":
        print("Inspect body_points.ply / leg_points.ply in CloudCompare.")
        return 0

    fit = fit_parametric_model(
        prep.body_xyz,
        prep.legs_xyz,
        prep.transform,
        prep.stats,
        cfg.get("fit", {}),
    )
    write_model_outputs(fit, output_dir)
    print("\n".join(fit.report_lines))
    if only == "fit":
        return 0

    cad = build_cad_model(fit.model, output_dir)
    print(f"Visual mesh: {cad.visual_path} ({cad.visual_path.stat().st_size} bytes)")
    print(f"Collision boxes: {len(cad.collision_boxes)}")
    print(f"Debug: {cad.debug_path}")
    mesh = cad.visual_path
    print(f"STL AABB {mesh.name}", mesh_bounds(mesh))
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "-c",
        "--config",
        type=Path,
        default=SCRIPT_DIR.parent / "config" / "measure_cargo.yaml",
    )
    action = parser.add_mutually_exclusive_group()
    action.add_argument(
        "--only",
        choices=["preprocess", "fit", "cad"],
        default=None,
        help="preprocess | fit | cad (default: full pipeline)",
    )
    action.add_argument("--install-meshes", action="store_true",
                        help="Install both existing output meshes without fitting the cloud again")
    args = parser.parse_args()

    if not args.config.exists():
        example = args.config.parent / "measure_cargo.yaml.example"
        print(f"Config missing: {args.config}\nCopy: cp {example} {args.config}", file=sys.stderr)
        return 1

    cfg = load_config(args.config)
    output_dir = Path(cfg.get("output_dir", "./output")).expanduser()
    if args.install_meshes:
        try:
            print("Installed", install_meshes(output_dir / "meshes", "airport_container_measured"))
        except (OSError, ValueError) as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 1
        return 0
    return run(cfg, args.only, output_dir)


if __name__ == "__main__":
    raise SystemExit(main())
