"""Check passive capture profiles without contacting ROS or starting a bag."""
from pathlib import Path
import shlex
import subprocess

import yaml


HERE = Path(__file__).resolve().parent


def preview(*options):
    result = subprocess.run(
        ["bash", str(HERE / "record.sh"), *options],
        capture_output=True, text=True, check=True,
    )
    assert result.stdout.startswith("Preview only.")
    command = shlex.split(result.stdout)
    return command[command.index("-o") + 2:]


def test_d555_supplements_lidar_without_changing_default():
    lidar = preview()
    assert "/livox/lidar" in lidar and "/uld_occ_observer/receipts" in lidar
    assert not any("d555" in topic for topic in lidar)
    dual = preview("--d555")
    assert dual[:len(lidar)] == lidar
    assert len(dual) == len(set(dual))
    extra = set(dual) - set(lidar)
    assert extra == {
        "/camera/d555/depth/image_rect_raw", "/camera/d555/depth/camera_info",
        "/camera/d555/aligned_depth_to_color/image_raw",
        "/camera/d555/aligned_depth_to_color/camera_info",
        "/camera/d555/depth/metadata", "/clock_sync/d555",
    }
    qos = yaml.safe_load((HERE / "qos.yaml").read_text())
    assert all(qos[topic]["reliability"] == "best_effort" for topic in extra)


def test_invalid_profile_cannot_start_capture():
    result = subprocess.run(
        ["bash", str(HERE / "record.sh"), "--d555", "--record", "../bad"],
        capture_output=True, text=True,
    )
    assert result.returncode == 2
