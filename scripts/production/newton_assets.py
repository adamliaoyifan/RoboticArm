"""Export the approved Newton asset package out of historical evidence (A5).

Reads the pinned `15-n02/86f2cef0` release, the `14-support/a3ddb216` kernel
roles and drop fixtures, and every transitive mesh, scene mesh, texture and
scene-calibration dependency, rewrites the drop manifests' absolute evidence
paths to package-relative paths, and writes a deterministic manifest. The old
evidence tree stays read-only; the package root is what `--newton-assets`
selects from now on.

Commands:
  export    --source EVIDENCE_ROOT --out PACKAGE_DIR [--repo-root DIR]
  verify    PACKAGE_DIR
  inventory --source EVIDENCE_ROOT [--repo-root DIR]
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from typing import NamedTuple
import shutil
from io import BytesIO

import numpy as np

from luggage_newton import assets
from luggage_newton.assets import (CARGO_MESH, CARRYON_TEXTURE, CARRYON_TEXTURE_SHA256,
                                   FLOOR_MESH, SCHEMA, ULD_DIR, drop_manifest, verify_assets)

EXPORT_VERSION = 1
N02 = "15-n02/86f2cef0"
N01 = "14-support/a3ddb216"
TEXTURE = "13-a/0cadd694/checks/carryon/surface/render.npz"
CARGO = "01/cargo/suitcase_carryon.stl"
FLOOR = "01/uld-cut/floor_box.stl"
ULD_PIECES = "13-a/0cadd694/checks/a/"
SCENE_YAML = "src/luggage_description/config/scene_tf_deploy_update.yaml"

VERBATIM = (
    (N02, "release.json", assets.RELEASE_JSON, "release"),
    (N02, "s20.urdf", assets.S20_URDF, "robot_model"),
    (N02, "model.json", assets.MODEL_JSON, "model"),
    (N02, "independent.json", assets.COLLISION_PAIRS, "collision_pairs"),
    (N02, "fk/report.json", assets.FK_REPORT, "fk_report"),
    (N02, "fk/scene.urdf", assets.SCENE_URDF, "scene_urdf"),
    (N02, "fk/scene.srdf", assets.SCENE_SRDF, "scene_srdf"),
    (N02, "robot/manifest.json", assets.ROBOT_MANIFEST, "robot_manifest"),
    (N02, "pickup_observe_sim/depth.npz", assets.WORLD_MESH, "scene_mesh"),
    (N01, "roles.json", assets.ROLES_JSON, "roles"),
    ("", TEXTURE, CARRYON_TEXTURE, "carryon_texture"),
    ("", CARGO, CARGO_MESH, "cargo_mesh"),
    ("", FLOOR, FLOOR_MESH, "floor_mesh"),
)


def load(path):
    return json.loads(path.read_bytes())


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def repo_root():
    return Path(__file__).resolve().parents[2]


DROP_PINS = {
    "A-0.005": "3ad2df6c0131fb1abd7ebeb50c8255efe7194e19d8ffee2b65b12929381a6ee9",
    "A-0.01": "9e0fa51cfeeca81fcd5e18b85fb434898a1c8c52366117cd244437b387e9a33d",
}
DROP_FIELDS = """release steps frame case dt gravity_m_s2 floor_box mass_kg inertia_kg_m2 mu gap_m
solver device contact_max iterations instances static_first cargo_shapes common_anchors
candidate_sha256 guide swept_contacts keep_separated""".split()


def runtime_bytes(relative, origin):
    if relative == assets.WORLD_MESH:
        with np.load(origin, allow_pickle=False) as data:
            buf = BytesIO()
            np.savez(buf, vertices=data["vertices"], faces=data["faces"])
            return buf.getvalue()
    if relative == assets.COLLISION_PAIRS:
        value = [row[1:] for row in load(origin)["pickup_observe_sim"]["distances"]]
    elif relative == assets.ROLES_JSON:
        roles = load(origin)
        value = {"role_kernels": {"1-0": roles["role_kernels"]["1-0"]},
                 "kernels": {"integrator": roles["kernels"]["integrator"]}}
    else:
        return origin.read_bytes()
    return json.dumps(value, sort_keys=True, allow_nan=False).encode()


class ExportPlan(NamedTuple):
    metadata: dict
    entries: list[tuple[str, Path, str]]
    drops: dict


def collect(source, repo) -> ExportPlan:
    source, repo = Path(source), Path(repo)
    release = load(source / N02 / assets.RELEASE_JSON)
    require(sha(source / N02 / assets.RELEASE_JSON) == assets.RELEASE, "unapproved N02 release")
    require(release["passed"], "N02 release did not pass")
    report = load(source / N02 / assets.FK_REPORT)
    require(sha(source / N02 / assets.FK_REPORT) == release["evidence_sha256"]["fk/report.json"],
            "changed FK report")
    require(sha(source/N01/"roles.json") == release["n01_candidate_sha256"], "unapproved kernels")
    for key in ("independent.json", "s20.urdf", "model.json", "fk/scene.urdf", "fk/scene.srdf"):
        require(sha(source/N02/key) == release["evidence_sha256"][key], f"unapproved {key}")
    robot = load(source / N02 / assets.ROBOT_MANIFEST)
    require(sha(source / N02 / assets.ROBOT_MANIFEST) == release["s20_manifest_sha256"],
            "changed robot manifest")
    scene_yaml = (repo / SCENE_YAML).read_bytes()
    require(sha256(scene_yaml).hexdigest() == report["scene_sha256"],
            f"{SCENE_YAML} differs from the pinned scene calibration")
    texture = source / TEXTURE
    require(sha(texture) == CARRYON_TEXTURE_SHA256, "changed carryon texture")

    infos = {}
    for name, pin in DROP_PINS.items():
        path = source / N01 / "q06" / "drops" / name / "manifest.json"
        require(sha(path) == pin, f"unapproved drop {name}")
        info = load(path)
        require(info["solver"] == "Kamino" and info["candidate_sha256"] == release["n01_candidate_sha256"],
                f"drop {name} pins a foreign candidate")
        require(info["floor_path"] == info["uld"][-1], f"drop {name} floor is not the last solid")
        unmapped = [value for value in info["sha256"] if value not in set(info["uld"]) | {info["cargo"]}]
        require(not unmapped, f"drop {name} hashes unknown files: {unmapped}")
        for value, pin in info["sha256"].items():
            require(sha(source / Path(value).relative_to(source)) == pin,
                    f"changed mesh {value}")
        infos[name] = info

    mapping = {}
    for info in infos.values():
        for value in [info["cargo"], info["floor_path"], *info["uld"]]:
            relative = Path(value).relative_to(source).as_posix()
            if relative == CARGO:
                mapped = CARGO_MESH
            elif relative == FLOOR:
                mapped = FLOOR_MESH
            elif relative.startswith(ULD_PIECES):
                mapped = f"{ULD_DIR}/{Path(relative).name}"
            else:
                raise ValueError(f"unmapped drop dependency {relative}")
            require(mapping.setdefault(relative, mapped) == mapped,
                    f"conflicting drop mapping for {relative}")

    entries = [(dest, source / prefix / origin, role)
               for prefix, origin, dest, role in VERBATIM]
    entries.append((assets.SCENE_CALIBRATION, repo / SCENE_YAML, "scene_calibration"))
    robot_files = sorted({item["file"] for entry in robot["assets"].values() for item in entry["files"]})
    entries.extend((f"robot/{name}", source / N02 / "robot" / name, "robot_mesh")
                   for name in robot_files)
    entries.extend((f"{ULD_DIR}/{Path(relative).name}", source / relative, "uld_mesh")
                   for relative in sorted(mapping)
                   if relative.startswith(ULD_PIECES))

    drops = {}
    for name, info in infos.items():
        def mapped(value):
            return mapping[Path(value).relative_to(source).as_posix()]

        rewritten = dict({k:info[k] for k in DROP_FIELDS}, cargo=mapped(info["cargo"]), floor_path=mapped(info["floor_path"]),
                         uld=[mapped(value) for value in info["uld"]],
                         sha256={mapped(key): value for key, value in info["sha256"].items()},
                         loaded={mapped(key): value for key, value in info["loaded"].items()})
        require(not any(Path(value).is_absolute() for value in rewritten["sha256"]),
                f"drop {name} kept an absolute path")
        drops[name] = (rewritten,
                       json.dumps(rewritten, indent=2, allow_nan=False).encode() + b"\n")

    metadata = dict(
        export_version=EXPORT_VERSION,
        n01_candidate_sha256=release["n01_candidate_sha256"],
        s20_manifest_sha256=release["s20_manifest_sha256"],
        scene_sha256=report["scene_sha256"],
        scene_revision=release["scene_revision"],
        source_commit=release["commit"],
        source_asset_commit=release["asset_commit"],
        solver="Kamino",
        dts_s=sorted({info["dt"] for info in infos.values()}),
        box_model=dict(name="carryon-A", mass_kg=next(iter(infos.values()))["mass_kg"]),
        units=dict(length="m", mass="kg", time="s", angle="rad", force="N"),
        frames=dict(world_root="container_link", arm_base="elfin_base_link",
                    pickup_platform="pickup_platform_link",
                    sensors=["camera_link", "camera_depth_optical_frame",
                             "livox_frame", "mid360_mount_frame"]),
    )
    return ExportPlan(metadata, entries, drops)


def export(source, out, repo):
    source, out, repo = Path(source).resolve(), Path(out).resolve(), Path(repo).resolve()
    require(out != source and out not in source.parents and source not in out.parents,
            "output directory must be disjoint from the evidence root")
    if out.exists():
        raise ValueError(f"output directory is not fresh: {out}")
    metadata, entries, drops = collect(source, repo)

    files = {}
    out.mkdir(parents=True)
    try:
        for relative, origin, role in entries:
            data = runtime_bytes(relative, origin)
            target = out / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            try:
                provenance = origin.relative_to(source).as_posix()
            except ValueError:
                provenance = SCENE_YAML
            files[relative] = dict(sha256=sha256(data).hexdigest(), size=len(data),
                                   role=role, source=provenance)
        for name, (rewritten, data) in drops.items():
            target = out / drop_manifest(name)
            target.parent.mkdir(parents=True)
            target.write_bytes(data)
            files[drop_manifest(name)] = dict(sha256=sha256(data).hexdigest(), size=len(data),
                                              role="drop_manifest",
                                              source=f"{N01}/q06/drops/{name}/manifest.json")
        package = dict(metadata, schema=SCHEMA,
                       release_sha256=files[assets.RELEASE_JSON]["sha256"],
                       drops={name: dict(dt=rewritten["dt"], sha256=files[drop_manifest(name)]["sha256"])
                              for name, (rewritten, _) in drops.items()},
                       files=files)
        (out / assets.MANIFEST).write_bytes(
            json.dumps(package, indent=2, sort_keys=True, allow_nan=False).encode() + b"\n")
    except Exception:
        shutil.rmtree(out, ignore_errors=True)
        raise
    return verified_package(out)


def verified_package(out):
    digest = verify_assets(out)
    manifest = assets.read_manifest(out)
    return dict(manifest_sha256=digest, files=len(manifest["files"]),
                bytes=sum(record["size"] for record in manifest["files"].values()),
                package=str(out))


def inventory(source, repo):
    metadata, entries, drops = collect(Path(source), Path(repo))
    roles = {}
    for relative, _, role in entries:
        roles.setdefault(role, []).append(relative)
    for name, (rewritten, _) in drops.items():
        roles.setdefault("drop_manifest", []).append(drop_manifest(name))
    return dict(metadata=metadata,
                files={role: sorted(paths) for role, paths in sorted(roles.items())})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("export", "verify", "inventory"))
    parser.add_argument("root", type=Path, nargs="?", help="package directory for verify")
    parser.add_argument("--source", type=Path, help="newton-migration evidence root")
    parser.add_argument("--out", type=Path, help="fresh package output directory")
    parser.add_argument("--repo-root", type=Path, default=None,
                        help="workspace holding %s (default: this checkout)" % SCENE_YAML)
    args = parser.parse_args()
    repo = args.repo_root or repo_root()
    if args.command == "verify":
        if not args.root:
            parser.error("verify needs a package directory")
        print(json.dumps(verified_package(args.root)))
    elif args.command == "export":
        if not args.source or not args.out:
            parser.error("export needs --source and --out")
        print(json.dumps(export(args.source, args.out, repo)))
    else:
        if not args.source:
            parser.error("inventory needs --source")
        print(json.dumps(inventory(args.source, repo), indent=2))


if __name__ == "__main__":
    main()
