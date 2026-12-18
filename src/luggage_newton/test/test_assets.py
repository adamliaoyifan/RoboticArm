"""Newton asset package contract: verification, closure, and fixture anchoring."""

import json
from pathlib import Path
import py_compile
import subprocess
import sys

import pytest

from luggage_newton import inputs
from luggage_newton.assets import SCHEMA, verify_assets


def sha(data):
    from hashlib import sha256
    return sha256(data).hexdigest()


def drop_bytes(dt, candidate):
    info = {
        "cargo": "meshes/cargo/suitcase_carryon.stl",
        "uld": ["meshes/uld/0.stl", "meshes/uld/floor_box.stl"],
        "floor_path": "meshes/uld/floor_box.stl",
        "sha256": {
            "meshes/cargo/suitcase_carryon.stl": "0" * 64,
            "meshes/uld/0.stl": "1" * 64,
            "meshes/uld/floor_box.stl": "2" * 64,
        },
        "loaded": {
            "meshes/cargo/suitcase_carryon.stl": "0" * 64,
            "meshes/uld/0.stl": "1" * 64,
            "meshes/uld/floor_box.stl": "2" * 64,
        },
        "candidate_sha256": candidate,
        "solver": "Kamino",
        "dt": dt,
    }
    return json.dumps(info, indent=2).encode() + b"\n"


def build_package(root, drops=("A-0.005", "A-0.01"), mutate=None):
    """Write a structurally valid package; `mutate(root, files, manifest)` breaks it."""
    roles = json.dumps({
        "role_kernels": {"1-0": "kernel-pin"},
        "kernels": {"integrator": "integrator-pin"}}).encode()
    robot_manifest = json.dumps({
        "assets": {"package://x/a.stl": {"files": [{"file": "a.stl", "sha256": "m" * 64}]}}},
    ).encode()
    candidate = sha(roles)
    files = {
        "release.json": json.dumps({
            "gate": "N02", "passed": True,
            "n01_candidate_sha256": candidate,
            "s20_manifest_sha256": sha(robot_manifest),
            "evidence_sha256": {}}).encode(),
        "roles.json": roles,
        "robot/manifest.json": robot_manifest,
        "robot/a.stl": b"mesh-a",
        "model.json": b'{"triangles_by_shape": {}}',
        "independent.json": b'{"pickup_observe_sim": {"distances": []}}',
        "fk/report.json": b'{"validation": {}}',
        "fk/scene.urdf": b"<robot/>",
        "fk/scene.srdf": b"<robot/>",
        "scene/scene_tf_deploy_update.yaml": b"scene: calibration\n",
        "pickup_observe_sim/depth.npz": b"PK depth",
        "carryon/render.npz": b"PK texture",
        "meshes/cargo/suitcase_carryon.stl": b"cargo-mesh",
        "meshes/uld/0.stl": b"uld-piece",
        "meshes/uld/floor_box.stl": b"floor-mesh",
        "drops/A-0.005/manifest.json": drop_bytes(0.005, candidate),
        "drops/A-0.01/manifest.json": drop_bytes(0.01, candidate),
    }
    files = {name: data for name, data in files.items()
             if not name.startswith("drops/") or name.split("/")[1] in drops}
    manifest = {
        "schema": SCHEMA,
        "export_version": 1,
        "release_sha256": sha(files["release.json"]),
        "n01_candidate_sha256": sha(files["roles.json"]),
        "s20_manifest_sha256": sha(files["robot/manifest.json"]),
        "scene_sha256": sha(files["scene/scene_tf_deploy_update.yaml"]),
        "solver": "Kamino",
        "dts_s": [0.005, 0.01][:len(drops)],
        "drops": {name: dict(dt=0.005 if name == "A-0.005" else 0.01,
                             sha256=sha(files[f"drops/{name}/manifest.json"]))
                  for name in drops},
        "files": {name: dict(sha256=sha(data), size=len(data), role="test", source=name)
                  for name, data in files.items()},
    }
    if mutate is not None:
        files, manifest = mutate(root, files, manifest)
    for name, data in files.items():
        target = root / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    write_manifest(root, manifest)
    return root


def write_manifest(root, manifest):
    (root / "manifest.json").write_bytes(
        json.dumps(manifest, indent=2, sort_keys=True).encode() + b"\n")


def test_verify_returns_stable_manifest_sha(tmp_path):
    root = build_package(tmp_path / "one")
    other = build_package(tmp_path / "two")
    first = verify_assets(root)
    assert first == verify_assets(root) == verify_assets(other)
    assert len(first) == 64


def test_tampered_byte_is_rejected(tmp_path):
    root = build_package(tmp_path / "pkg")
    target = root / "meshes/uld/0.stl"
    target.write_bytes(target.read_bytes() + b"x")
    with pytest.raises(ValueError, match="changed asset size"):
        verify_assets(root)


def test_tampered_content_is_rejected(tmp_path):
    root = build_package(tmp_path / "pkg")
    target = root / "meshes/uld/0.stl"
    target.write_bytes(target.read_bytes()[:-1] + b"y")
    with pytest.raises(ValueError, match="changed asset content"):
        verify_assets(root)


def test_missing_file_is_rejected(tmp_path):
    root = build_package(tmp_path / "pkg")
    (root / "carryon/render.npz").unlink()
    with pytest.raises(ValueError, match="missing asset file"):
        verify_assets(root)


def test_undeclared_file_is_rejected(tmp_path):
    root = build_package(tmp_path / "pkg")
    (root / "meshes/uld/extra.stl").write_bytes(b"stowaway")
    with pytest.raises(ValueError, match="undeclared file"):
        verify_assets(root)


def test_symlink_is_rejected(tmp_path):
    root = build_package(tmp_path / "pkg")
    target = root / "meshes/cargo/suitcase_carryon.stl"
    target.unlink()
    target.symlink_to(root / "meshes/uld/floor_box.stl")
    with pytest.raises(ValueError, match="symlink"):
        verify_assets(root)


def test_path_traversal_is_rejected(tmp_path):
    def mutate(root, files, manifest):
        data = b"secret"
        manifest["files"]["../outside.stl"] = dict(sha256=sha(data), size=len(data),
                                                   role="test", source="x")
        return files, manifest

    root = build_package(tmp_path / "pkg", mutate=mutate)
    with pytest.raises(ValueError, match="unsafe asset path"):
        verify_assets(root)


def test_drop_referencing_undeclared_file_is_rejected(tmp_path):
    def mutate(root, files, manifest):
        data = json.loads(files["drops/A-0.01/manifest.json"])
        data["uld"].append("meshes/uld/missing.stl")
        files["drops/A-0.01/manifest.json"] = json.dumps(data, indent=2).encode() + b"\n"
        manifest["drops"]["A-0.01"]["sha256"] = sha(files["drops/A-0.01/manifest.json"])
        manifest["files"]["drops/A-0.01/manifest.json"] = dict(
            sha256=sha(files["drops/A-0.01/manifest.json"]),
            size=len(files["drops/A-0.01/manifest.json"]), role="test", source="x")
        return files, manifest

    root = build_package(tmp_path / "pkg", mutate=mutate)
    with pytest.raises(ValueError, match="undeclared files"):
        verify_assets(root)


def test_cross_dt_drop_mixing_is_rejected(tmp_path):
    def mutate(root, files, manifest):
        manifest["drops"]["A-0.01"]["dt"] = 0.005
        return files, manifest

    root = build_package(tmp_path / "pkg", mutate=mutate)
    with pytest.raises(ValueError, match="step mismatch"):
        verify_assets(root)


def test_robot_mesh_omission_is_rejected(tmp_path):
    def mutate(root, files, manifest):
        del manifest["files"]["robot/a.stl"]
        return files, manifest

    root = build_package(tmp_path / "pkg", mutate=mutate)
    (root / "robot/a.stl").unlink()
    with pytest.raises(ValueError, match="missing from manifest"):
        verify_assets(root)


def test_anchor_rejects_absolute_and_escaping_paths(tmp_path):
    root = build_package(tmp_path / "pkg")
    with pytest.raises(ValueError, match="absolute path"):
        inputs._anchor(root, "/etc/passwd")
    with pytest.raises(ValueError, match="escapes the asset root"):
        inputs._anchor(root, "../../etc/passwd")
    anchored = inputs._anchor(root, "meshes/uld/floor_box.stl")
    assert anchored == str((root / "meshes/uld/floor_box.stl").resolve())


def test_fixture_anchors_mesh_paths_at_package_root(tmp_path, monkeypatch):
    root = build_package(tmp_path / "pkg")
    monkeypatch.setattr(inputs, "RELEASE", sha((root / "release.json").read_bytes()))

    info, kernels = inputs.fixture(root, 10)
    assert kernels == dict(kernel="kernel-pin", integrator="integrator-pin")
    assert info["cargo"] == str((root / "meshes/cargo/suitcase_carryon.stl").resolve())
    assert info["floor_path"] == str((root / "meshes/uld/floor_box.stl").resolve())
    assert info["uld"] == [str((root / "meshes/uld/0.stl").resolve()), info["floor_path"]]
    assert set(info["loaded"]) == set(info["sha256"]) == {
        info["cargo"], str((root / "meshes/uld/0.stl").resolve()), info["floor_path"]}
    assert info["dt"] == 0.01


def test_fixture_rejects_foreign_release_and_missing_drop(tmp_path, monkeypatch):
    root = build_package(tmp_path / "pkg", drops=("A-0.01",))
    monkeypatch.setattr(inputs, "RELEASE", "0" * 64)
    with pytest.raises(ValueError, match="changed input"):
        inputs.fixture(root, 10)
    monkeypatch.setattr(inputs, "RELEASE", sha((root / "release.json").read_bytes()))
    with pytest.raises(ValueError, match="no A-0.005 drop"):
        inputs.fixture(root, 5)


def test_isolated_worker_loads_the_contract(tmp_path):
    package = build_package(tmp_path / "pkg")
    source = str(Path(inputs.__file__).resolve().parents[1])
    probe = ("import sys; sys.path.insert(0, %r); "
             "from luggage_newton.assets import verify_assets; "
             "print(verify_assets(%r))" % (source, str(package)))
    done = subprocess.run([sys.executable, "-I", "-c", probe],
                          capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
    assert done.stdout.strip() == verify_assets(package)


def test_exporter_compiles():
    source = Path(__file__).resolve().parents[3] / "scripts/production/newton_assets.py"
    py_compile.compile(str(source), doraise=True)


def test_release_requires_both_approval_and_matching_receipt(tmp_path, monkeypatch):
    from luggage_newton import assets
    root = build_package(tmp_path / 'pkg')
    digest = verify_assets(root)
    with pytest.raises(ValueError, match='NEWTON_ASSET_RELEASE_MISMATCH'):
        assets.require_release(root, digest)
    monkeypatch.setattr(assets, 'APPROVED_PACKAGE', digest)
    assert assets.require_release(root, digest) == digest
    with pytest.raises(ValueError, match='NEWTON_ASSET_RELEASE_MISMATCH'):
        assets.require_release(root, '0' * 64)


def test_recorded_release_checks_both_workers():
    from luggage_newton.assets import APPROVED_PACKAGE, verify_recorded_release
    manifest = dict(newton_assets_sha256=APPROVED_PACKAGE)
    hello = dict(assets_sha256=APPROVED_PACKAGE)
    verify_recorded_release(manifest, hello)
    for changed, worker in ((manifest, {}), ({}, hello), (manifest, dict(assets_sha256='other')),
                            (dict(newton_assets_sha256='other'), dict(assets_sha256='other'))):
        with pytest.raises(ValueError, match='NEWTON_RECORDED_RELEASE_MISMATCH'):
            verify_recorded_release(changed, worker)
