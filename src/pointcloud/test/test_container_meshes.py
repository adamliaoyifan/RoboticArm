from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml

POINTCLOUD = Path(__file__).resolve().parents[1]
NAMES = ("container_visual.stl", "container_collision.stl")


@pytest.fixture
def catalog(tmp_path):
    root = tmp_path/"src"
    pc = root/"pointcloud"
    destination = root/"luggage_description/meshes/airport_container_real"
    destination.mkdir(parents=True)
    (destination/"container_collision_physics.stl").write_bytes(b"physics")
    for name in NAMES:
        (destination/name).write_bytes(b"original")
    (pc/"scripts").mkdir(parents=True)
    for script in ("generate_real_container_meshes.py", "cargo_cad_model.py"):
        shutil.copy2(POINTCLOUD/"scripts"/script, pc/"scripts")
    config = yaml.safe_load((POINTCLOUD/"config/real_container_meshes.yaml").read_text())
    config.update(input_stl=str(POINTCLOUD/"realcontainer.STL"), output_dir=str(pc/"output"))
    path = pc/"settings.yaml"
    path.write_text(yaml.safe_dump(config))
    return pc, destination, path


def test_generated_meshes_and_explicit_install(catalog):
    pc, destination, path = catalog
    command = [sys.executable, str(pc/"scripts/generate_real_container_meshes.py"), "-c", str(path)]
    subprocess.run(command, cwd=pc, check=True)
    generated = pc/"output/airport_container_real/meshes"
    assert {p.name for p in generated.iterdir()} == set(NAMES)
    reviewed = {name: (generated/name).read_bytes() for name in NAMES}
    for name in NAMES:
        assert (destination/name).read_bytes() == b"original"
        assert (generated/name).stat().st_size > 84
    config = yaml.safe_load(path.read_text())
    config["input_stl"] = str(pc/"offline.stl")
    path.write_text(yaml.safe_dump(config))
    subprocess.run([*command, "--install-meshes"], cwd=pc, check=True)
    for name in NAMES:
        assert (destination/name).read_bytes() == (generated/name).read_bytes() == reviewed[name]
    assert (destination/"container_collision_physics.stl").read_bytes() == b"physics"


def test_incomplete_pair_preserves_both_installed_files(catalog, monkeypatch):
    pc, destination, _ = catalog
    monkeypatch.syspath_prepend(str(pc/"scripts"))
    import cargo_cad_model

    monkeypatch.setattr(cargo_cad_model, "__file__", str(pc/"scripts/cargo_cad_model.py"))
    (pc/NAMES[0]).write_bytes(b"changed")
    with pytest.raises(FileNotFoundError):
        cargo_cad_model.install_meshes(pc, destination.name)
    for name in NAMES:
        assert (destination/name).read_bytes() == b"original"
    with pytest.raises(ValueError):
        cargo_cad_model.install_meshes(pc, "../meshes")


@pytest.fixture
def measured(catalog):
    import open3d as o3d

    pc, destination, path = catalog
    for script in (POINTCLOUD/"scripts").glob("*.py"):
        shutil.copy2(script, pc/"scripts")
    target = destination.with_name("airport_container_measured")
    target.mkdir()
    meshes = pc/"reviewed"/"meshes"
    meshes.mkdir(parents=True)
    for i, name in enumerate(NAMES, 1):
        (target/name).write_bytes(b"original")
        mesh = o3d.geometry.TriangleMesh.create_box(width=float(i))
        mesh.compute_vertex_normals()
        assert o3d.io.write_triangle_mesh(str(meshes/name), mesh)
    path.write_text(yaml.safe_dump(dict(input_las="offline.las", output_dir="reviewed")))
    command = [sys.executable, str(pc/"scripts/measure_cargo_from_las.py"), "-c", str(path), "--install-meshes"]
    return command, pc, meshes, target


def test_measured_install_uses_reviewed_pair_without_cloud(measured):
    command, pc, meshes, target = measured
    originals = {name: (meshes/name).read_bytes() for name in NAMES}
    assert originals[NAMES[0]] != originals[NAMES[1]]
    subprocess.run(command, cwd=pc, check=True)
    for name, data in originals.items():
        assert (meshes/name).read_bytes() == (target/name).read_bytes() == data


@pytest.mark.parametrize("damage", ["missing", "empty", "corrupt", "fit", "cad", "preprocess"])
def test_measured_install_fails_before_replacing_either_file(measured, damage):
    command, pc, meshes, target = measured
    collision = meshes/NAMES[1]
    if damage == "missing":
        collision.unlink()
    elif damage in ("empty", "corrupt"):
        collision.write_bytes(b"" if damage == "empty" else b"broken")
    else:
        command.extend(["--only", damage])
    result = subprocess.run(command, cwd=pc, capture_output=True, text=True)
    assert result.returncode == (2 if "--only" in command else 1)
    assert "offline.las" not in result.stderr
    for name in NAMES:
        assert (target/name).read_bytes() == b"original"
