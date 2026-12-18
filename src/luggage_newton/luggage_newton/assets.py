"""Newton asset package contract: fixed layout, manifest schema, verification.

A package is one directory with a `manifest.json` that declares every other
file with its SHA256, size, role and legacy source. All runtime consumers
resolve paths only inside the package root passed as `--newton-assets`.
This module stays pure (stdlib only) so `-I` isolated workers can load it.
"""
from hashlib import sha256
import json
import os
from pathlib import Path

SCHEMA = "luggage.newton.assets/1"
MANIFEST = "manifest.json"
APPROVED_PACKAGE = "a555777d4178535322fdafbd0590e3a0846eba879c9160c27e73a184c488d8ab"

RELEASE = "ccb210944d58e02b5c21e0f40495553494888bc79d49e93bad18a9716e6d2f17"
CARRYON_TEXTURE_SHA256 = "42ba76f762c1e21c94c3c46cc241f66518999a904616792017085c7e5d9d63fb"

RELEASE_JSON = "release.json"
ROLES_JSON = "roles.json"
S20_URDF = "s20.urdf"
MODEL_JSON = "model.json"
COLLISION_PAIRS = "collision_pairs.json"
FK_REPORT = "fk/report.json"
SCENE_URDF = "fk/scene.urdf"
SCENE_SRDF = "fk/scene.srdf"
ROBOT_MANIFEST = "robot/manifest.json"
WORLD_MESH = "world_mesh.npz"
SCENE_CALIBRATION = "scene/scene_tf_deploy_update.yaml"
CARRYON_TEXTURE = "carryon/render.npz"
CARGO_MESH = "meshes/cargo/suitcase_carryon.stl"
FLOOR_MESH = "meshes/uld/floor_box.stl"
ULD_DIR = "meshes/uld"


def drop_manifest(name):
    return f"drops/{name}/manifest.json"


def read_manifest(root):
    """Parse and schema-check the package manifest without verifying contents."""
    data = (Path(root) / MANIFEST).read_bytes()
    manifest = json.loads(data)
    if manifest.get("schema") != SCHEMA:
        raise ValueError(f"unsupported asset manifest schema in {root}")
    return manifest


def _safe(root, relative):
    if not relative:
        raise ValueError("empty asset path")
    path = Path(relative)
    if path.is_absolute() or ".." in path.parts:
        raise ValueError(f"unsafe asset path {relative!r}")
    resolved = (root / path).resolve()
    if root.resolve() not in resolved.parents:
        raise ValueError(f"asset path escapes the package root: {relative!r}")
    return resolved


def _hash(path):
    digest = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 ** 2), b""):
            digest.update(block)
    return digest.hexdigest()


def _entry(root, relative, record):
    _safe(root, relative)
    path = root / relative
    if path.is_symlink():
        raise ValueError(f"asset file is a symlink: {relative}")
    if not path.is_file():
        raise ValueError(f"missing asset file {relative}")
    if path.stat().st_size != record["size"]:
        raise ValueError(f"changed asset size {relative}")
    if _hash(path) != record["sha256"]:
        raise ValueError(f"changed asset content {relative}")


def _cross_check(root, manifest):
    files = manifest["files"]
    for name, key in ((RELEASE_JSON, "release_sha256"),
                      (ROBOT_MANIFEST, "s20_manifest_sha256"),
                      (SCENE_CALIBRATION, "scene_sha256")):
        if manifest[key] != files[name]["sha256"]:
            raise ValueError(f"manifest pin mismatch for {name}")
    robot = json.loads((root / ROBOT_MANIFEST).read_bytes())
    referenced = [f"robot/{item['file']}" for entry in robot["assets"].values()
                  for item in entry["files"]]
    missing = sorted({relative for relative in referenced if relative not in files})
    if missing:
        raise ValueError(f"robot meshes missing from manifest: {missing}")
    if manifest["solver"] != "Kamino":
        raise ValueError("asset package is not a Kamino release")
    for name, drop in manifest["drops"].items():
        if name not in ("A-0.005", "A-0.01") or drop["dt"] != float(name[2:]):
            raise ValueError("drop step mismatch")
        if files[drop_manifest(name)]["sha256"] != drop["sha256"]:
            raise ValueError("drop manifest pin mismatch")
        info = json.loads((root / drop_manifest(name)).read_bytes())
        if info["dt"] != drop["dt"]:
            raise ValueError(f"drop {name} step mismatch")
        if info["solver"] != "Kamino" or info["candidate_sha256"] != manifest["n01_candidate_sha256"]:
            raise ValueError(f"drop {name} pins a foreign candidate")
        referenced = [info["cargo"], info["floor_path"], *info["uld"],
                      *info["sha256"], *info["loaded"]]
        undeclared = sorted({relative for relative in referenced if relative not in files})
        if undeclared:
            raise ValueError(f"drop {name} references undeclared files: {undeclared}")
        if info["floor_path"] != info["uld"][-1]:
            raise ValueError(f"drop {name} floor is not the last static solid")


def _walk(root):
    for parent, dirs, files in os.walk(root, followlinks=False):
        for name in dirs:
            if (Path(parent) / name).is_symlink():
                raise ValueError(f"symlink in asset package: {Path(parent, name)}")
        for name in files:
            path = Path(parent) / name
            if path.is_symlink():
                raise ValueError(f"symlink in asset package: {path}")
            yield path


def verified_manifest(root):
    """Verify the package and return (manifest, manifest SHA256)."""
    root = Path(root)
    if (root / MANIFEST).is_symlink():
        raise ValueError("asset manifest is a symlink")
    data = (root / MANIFEST).read_bytes()
    manifest = json.loads(data)
    if manifest.get("schema") != SCHEMA:
        raise ValueError(f"unsupported asset manifest schema in {root}")
    if manifest.get("export_version") != 1:
        raise ValueError("unsupported asset export version")
    files = manifest["files"]
    for relative, record in sorted(files.items()):
        _entry(root, relative, record)
    _cross_check(root, manifest)
    for path in _walk(root):
        relative = path.relative_to(root).as_posix()
        if relative != MANIFEST and relative not in files:
            raise ValueError(f"undeclared file in asset package: {relative}")
    return manifest, sha256(data).hexdigest()


def verify_assets(root: Path) -> str:
    """Verify one asset package against its manifest; return the manifest SHA256."""
    return verified_manifest(root)[1]


def require_release(root, expected=APPROVED_PACKAGE):
    digest = verify_assets(root)
    if digest != APPROVED_PACKAGE or digest != expected:
        raise ValueError('NEWTON_ASSET_RELEASE_MISMATCH')
    return digest


def verify_recorded_release(manifest, hello):
    if not (manifest.get('newton_assets_sha256') == hello.get('assets_sha256') == APPROVED_PACKAGE):
        raise ValueError('NEWTON_RECORDED_RELEASE_MISMATCH')
