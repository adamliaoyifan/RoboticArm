#!/usr/bin/env python3
"""Freeze both Humble hardware profiles from package files and expanded xacro."""
import argparse
from pathlib import Path
import sys

import yaml

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC / "luggage_description"))
sys.path.insert(0, str(SRC / "luggage_planning"))

from luggage_description.deploy_manifest import (
    ATLAS_BASENAME, ATLAS_DIR, build_deploy_manifest, profile_files,
)
from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_planning.deploy.deploy_profile import (
    DEPLOY_MANIFEST_BASENAME, SITE_MANIFEST_BASENAME, verify_atlas_pair,
)


def resolve(package, rel):
    return str(SRC / package / rel)


def generate(enabled):
    refs = profile_files(enabled)
    description = SRC / "luggage_description"

    def asset(name):
        return resolve(*refs[name]), refs[name][1]

    scene, _ = asset("scene")
    xml, _ = expand_and_patch(str(description / "urdf/elfin_s20_with_camera.urdf.xacro"),
                              config_path=scene, xacro_args=[])
    entries = []
    if enabled:
        base = f"{ATLAS_DIR}/{ATLAS_BASENAME}"
        npz = resolve("luggage_planning", base + ".npz")
        meta = resolve("luggage_planning", base + ".yaml")
        verify_atlas_pair(scene, asset("atlas_urdf")[0], npz, meta)
        entries.append(dict(payload=None, basename=ATLAS_BASENAME,
                            npz_path=npz, npz_rel=base + ".npz",
                            meta_path=meta, meta_rel=base + ".yaml"))
    model = Path(asset("urdf")[0])
    model.parent.mkdir(parents=True, exist_ok=True)
    model.write_bytes(xml.encode())
    manifest = build_deploy_manifest(
        scene=asset("scene"), srdf=asset("srdf"), urdf=asset("urdf"),
        atlas_enabled=enabled, atlas_entries=entries, payload_envelopes=[],
        resolve=resolve, provenance=dict(command="scripts/generate_deploy_asset_manifest.py",
                                         ros_distro="humble"))
    name = DEPLOY_MANIFEST_BASENAME if enabled else SITE_MANIFEST_BASENAME
    path = description / "config" / name
    path.write_text(yaml.safe_dump(manifest, sort_keys=True), encoding="utf-8")
    print(f"Wrote {path} and {model}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("site", "diagnostics", "both"), default="both")
    args = parser.parse_args()
    if args.profile != "diagnostics":
        generate(False)
    if args.profile != "site":
        generate(True)
