from pathlib import Path
import shutil
import subprocess
import sys

import pytest

import build
import workspace_layout


@pytest.mark.parametrize("name", [
    "luggage_gazebo", "gz_ros2_control", "ignition_rendering_vendor", "ignition_sensors_vendor",
])
@pytest.mark.parametrize("container", [
    "", "share", "lib", "share/ament_index/resource_index/packages",
    "other/share/colcon-core/packages", "local/lib/python3.10/dist-packages",
])
def test_runner_blocks_retired_packages_before_sourcing(tmp_path, container, name):
    root = tmp_path / "checkout with spaces"
    scripts = root / "scripts/production"
    scripts.mkdir(parents=True)
    for filename in ("workspace_layout.py", "run.sh"):
        shutil.copyfile(Path(__file__).with_name(filename), scripts/filename)
    prefix = root / "install"
    stale = prefix/container/name
    stale.parent.mkdir(parents=True)
    if container:
        stale.symlink_to(tmp_path/"removed")
    else:
        stale.mkdir()
    (prefix/"local_setup.bash").write_text("exit 77\n")
    result = subprocess.run(["bash", str(scripts/"run.sh"), "true"], capture_output=True, text=True)
    assert result.returncode == 2
    assert name in result.stderr
    assert stale.is_symlink() or stale.is_dir()


@pytest.mark.parametrize("kind", ["install", "build"])
def test_build_leaves_previous_prefix_intact(monkeypatch, tmp_path, kind):
    artifact = tmp_path/kind/"luggage_gazebo"
    artifact.mkdir(parents=True)
    previous = artifact/"previous"
    previous.write_bytes(b"archive")
    monkeypatch.setattr(sys, "argv", ["build.py", "--evidence", str(tmp_path/"evidence")])
    monkeypatch.setattr(build, "ROOT", tmp_path)
    monkeypatch.setattr(build.subprocess, "check_output", lambda *a, **kw: pytest.fail("colcon started"))
    with pytest.raises(SystemExit) as exc:
        build.main()
    assert exc.value.code == 2
    assert previous.read_bytes() == b"archive"


def test_retained_historical_assets_are_not_install_prefixes(tmp_path):
    prefix = tmp_path/"install"
    assets = prefix/"luggage_planning/share/luggage_planning/data/reachability_atlas_deploy_update_gazebo"
    assets.mkdir(parents=True)
    (tmp_path/"previous"/"luggage_gazebo").mkdir(parents=True)
    (prefix/"luggage_sim_runtime").mkdir()
    assert workspace_layout.retired_install_entries(prefix) == []
    assert workspace_layout.retired_install_entries(tmp_path/"absent") == []


@pytest.mark.parametrize("artifact", [
    "lib/libign_ros2_control-system.so",
    "lib/libgz_ros2_control-system.so",
    "other/lib/libgz_hardware_plugins.so",
    "lib/libignition-sensors6-gpu_lidar.so.6.8.0",
    "opt/ignition-rendering6/lib/libignition-rendering6.so.6",
    "other/lib/ign-rendering-6/engine-plugins/libignition-rendering6-ogre.so",
    "opt/ignition-rendering6/lib/ign-rendering-6/engine-plugins/libignition-rendering-ogre.so",
    "other/opt/ignition-rendering6/lib/ign-rendering-6/engine-plugins/libignition-rendering-ogre.so",
    "lib/libignition-rendering-ogre.so",
])
def test_retired_libraries_are_detected_without_package_metadata(tmp_path, artifact):
    prefix = tmp_path / "install"
    leftover = prefix / artifact
    leftover.parent.mkdir(parents=True)
    leftover.symlink_to(tmp_path / "removed")
    (leftover.parent / "libluggage_newton_arm.so").touch()
    assert workspace_layout.retired_install_entries(prefix) == [artifact]
