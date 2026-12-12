"""Offline recorder and replay contracts, with no driver startup."""
from pathlib import Path
import shlex
import struct
import subprocess

import pytest
from sensor_msgs.msg import CompressedImage
import yaml
import zstandard

from elfin_trajectory_executor.orin_zstd import decode_cloud, decode_depth
from elfin_trajectory_executor.record_topics import BY_ID, PRESETS, RAW
from elfin_trajectory_executor.recorded_inputs import check_sensors, replay_inputs

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"


def dry(tmp_path, *args, script="record.sh"):
    return subprocess.run([str(SCRIPTS / script), *args, "--dry-run", "-o", str(tmp_path),
                           "-n", "test bag"], capture_output=True, text=True, check=True).stdout


def test_continuous_matches_event_and_attach(tmp_path):
    command = shlex.split(dry(tmp_path, "continuous", "--storage", "mcap"))
    assert command == shlex.split(dry(tmp_path, "--attach", "--topics", "raw", "--storage", "mcap",
                                     script="record_site.sh"))
    assert command[:3] == ["ros2", "bag", "record"]
    assert command[command.index("-s") + 1] == "mcap"
    dry(tmp_path, "--mode", "attach", "--joints", "n", "--topics", "raw", "--storage", "mcap")
    out = tmp_path / "test bag" / "recorder.yaml"
    cfg = yaml.safe_load(out.read_text())["event_recorder"]["ros__parameters"]
    assert (cfg["pre_trigger_seconds"], cfg["post_trigger_seconds"]) == (10, 2)
    assert cfg["storage_id"] == "mcap"
    names = set(cfg["topics"] + cfg["context_topics"])
    assert names == {BY_ID[key].name for key in RAW}
    assert names <= set(command)
    for name in ("/camera/d555/color/image_raw", "/camera/d555/color/camera_info",
                 "/camera/d555/aligned_depth_to_color/camera_info",
                 "/camera/d555/aligned_depth_to_color/image_raw/zstd",
                 "/livox/lidar/zstd", "/elfin/joint_motion", "/elfin/robot_fault"):
        assert name in names
    for key in ("depth_raw", "livox_cloud", "yolo", "mask", "lidar_points"):
        assert BY_ID[key].name not in names
    types = dict(zip(cfg["topics"], cfg["types"]))
    assert types["/livox/lidar/zstd"] == "sensor_msgs/msg/CompressedImage"


def test_site_attach_defaults_to_native_map_inputs(tmp_path):
    command = shlex.split(dry(tmp_path, "--attach", script="record_site.sh"))
    assert command == shlex.split(dry(tmp_path, "continuous", "--topics", "native_occ"))
    assert command[:3] == ["ros2", "bag", "record"]
    assert {"/livox/lidar", "/livox/imu", "/joint_states", "/tf", "/tf_static",
            "/clock_sync/master", "/luggage/observation/lidar_points",
            "/luggage/observation/self_mask_status", "/uld_occ_observer/receipts",
            "/uld_occ_observer/validity", "/camera/d555/color/image_raw",
            "/camera/d555/aligned_depth_to_color/image_raw",
            "/camera/d555/color/camera_info",
            "/camera/d555/aligned_depth_to_color/camera_info"} <= set(command)
    assert not any(arg.endswith("/zstd") for arg in command)


@pytest.mark.parametrize("preset", ["native", "pick", "occ"])
def test_opt_in_profiles(tmp_path, preset):
    cmd = shlex.split(dry(tmp_path, "continuous", "--topics", preset))
    assert {BY_ID[k].name for k in PRESETS[preset]} <= set(cmd)
    assert ("/livox/lidar" in cmd) == (preset == "native")
    assert ("/livox/lidar/zstd" in cmd) == (preset != "native")
    assert ("/luggage/semantic/mask" in cmd) == (preset == "pick")
    assert ("/luggage/observation/lidar_points" in cmd) == (preset == "occ")


@pytest.mark.parametrize("args", [
    ["--mode", "real", "--joints", "y", "--topics", "raw"],
    ["continuous", "--topics", "unknown"],
    ["continuous", "--mode", "real"],
    ["continuous", "--storage", "other"],
    ["continuous", "--topics", "livox_custom,livox_cloud"],
])
def test_invalid_arguments_are_rejected(tmp_path, args):
    with pytest.raises(subprocess.CalledProcessError):
        dry(tmp_path, *args)


def write_manifest(path, keys, empty=()):
    entries = [{"topic_metadata": {"name": BY_ID[k].name, "type": BY_ID[k].msg_type},
                "message_count": 0 if k in empty else 1} for k in keys]
    (path / "metadata.yaml").write_text(yaml.safe_dump({
        "rosbag2_bagfile_information": {"topics_with_message_count": entries}}))


def test_source_selection_and_missing_intrinsics(tmp_path):
    write_manifest(tmp_path, RAW)
    check_sensors(tmp_path)
    assert replay_inputs(tmp_path) == ({"depth_transport": "zstd", "lidar_zstd": True}, False)
    write_manifest(tmp_path, PRESETS["site"])
    assert replay_inputs(tmp_path) == ({"color_transport": "jpeg", "depth_transport": "png"}, True)
    write_manifest(tmp_path, RAW + ("color_compressed", "livox_cloud", "depth_raw"))
    assert replay_inputs(tmp_path) == ({}, False)
    write_manifest(tmp_path, RAW, empty=("color_info",))
    with pytest.raises(ValueError, match="color_info"):
        check_sensors(tmp_path)


@pytest.mark.parametrize("key", ["color_raw", "depth_zstd", "color_compressed", "depth_raw"])
def test_check_warns_when_image_and_info_counts_differ(tmp_path, capsys, key):
    keys = RAW + ("color_compressed", "depth_raw")
    write_manifest(tmp_path, keys)
    check_sensors(tmp_path)
    assert not capsys.readouterr().err
    path = tmp_path / "metadata.yaml"
    manifest = yaml.safe_load(path.read_text())
    for entry in manifest["rosbag2_bagfile_information"]["topics_with_message_count"]:
        if entry["topic_metadata"]["name"] == BY_ID[key].name:
            entry["message_count"] = 3
    path.write_text(yaml.safe_dump(manifest))
    check_sensors(tmp_path)
    warning = capsys.readouterr().err
    assert BY_ID[key].name in warning and "3" in warning
    info = "color_info" if key.startswith("color") else "depth_info"
    assert BY_ID[info].name in warning and "1" in warning


def packet(kind, version, meta, raw):
    blob = struct.pack("<4sII", b"LZF1", version, len(meta)) + meta
    msg = CompressedImage(format=kind, data=blob + zstandard.ZstdCompressor().compress(raw))
    msg.header.frame_id = "original"
    msg.header.stamp.sec = 93
    return msg


def test_depth_delta_wraps_across_rows():
    meta = struct.pack("<IIIBH", 2, 2, 4, 0, 5) + b"16UC1"
    msg = packet("16UC1; zstd", 0x10301, meta, struct.pack("<4H", 5, 1, 65534, 3))
    restored = decode_depth(msg)
    assert restored.header == msg.header
    assert (restored.width, restored.height, restored.step, restored.encoding) == (2, 2, 4, "16UC1")
    assert bytes(restored.data) == struct.pack("<4H", 5, 6, 4, 7)
    msg.data[4] = 0
    with pytest.raises(ValueError):
        decode_depth(msg)


def test_cloud_layout_and_size_validation():
    meta = struct.pack("<IIIIBBH", 1, 2, 4, 8, 0, 1, 1)
    meta += struct.pack("<HcIBI", 1, b"x", 0, 7, 1)
    data = struct.pack("<ff", 1.23, -7.8)
    msg = packet("pointcloud2; zstd", 0x102, meta, data)
    restored = decode_cloud(msg)
    assert restored.header == msg.header
    assert restored.fields[0].name == "x"
    assert restored.is_dense and restored.point_step == 4 and restored.row_step == 8
    assert bytes(restored.data) == data
    for invalid in (meta[:8], meta[:-1], meta + b"x"):
        with pytest.raises(ValueError):
            decode_cloud(packet(msg.format, 0x102, invalid, data))
    with pytest.raises(ValueError):
        decode_cloud(packet(msg.format, 0x102, meta, b"tiny"))


def test_event_dry_run_does_not_overwrite_existing_capture(tmp_path):
    bag = tmp_path / "test bag"
    bag.mkdir()
    config = bag / "recorder.yaml"
    config.write_text("already captured")
    with pytest.raises(subprocess.CalledProcessError):
        dry(tmp_path, "--mode", "attach", "--joints", "n", "--topics", "raw")
    assert config.read_text() == "already captured"


def test_site_native_launch_uses_matching_producers(tmp_path):
    output = dry(tmp_path, "--mode", "pendant", "--joints", "n", "--topics", "native")
    assert "xfer_format:=0" in output
    assert "publish_raw:=true" in output
    assert "compress_rgbd:=false" in output
    assert "publish_joint_states:=false" in output


@pytest.mark.parametrize("profile,paused,custom", [
    ("raw", False, False), ("raw", True, False), ("raw", False, True),
    ("site", False, False), ("native", True, False),
])
def test_replay_launch_selects_decoder_and_player(tmp_path, monkeypatch, profile, paused, custom):
    import runpy
    from launch import LaunchContext

    launch = Path(__file__).resolve().parents[1] / "launch/replay_site.launch.py"
    play = runpy.run_path(str(launch))["_play"]
    for action in ("Node", "ExecuteProcess"):
        monkeypatch.setitem(play.__globals__, action, lambda **kwargs: kwargs)
    monkeypatch.setitem(play.__globals__, "get_package_share_directory", lambda _: str(tmp_path))
    write_manifest(tmp_path, PRESETS[profile])
    context = LaunchContext()
    context.launch_configurations.update(
        bag=str(tmp_path), start_paused=str(paused).lower(), qos="mine.yaml" if custom else "auto")
    *nodes, player = play(context)
    cmd = player["cmd"]
    assert ("--start-paused" in cmd) == (profile == "raw" or paused)
    assert ("--remap" in cmd) == (profile == "site")
    if profile == "native":
        assert not nodes
        return
    config = nodes[0]["parameters"][0]
    assert config["resume_on_ready"] == (profile == "raw" and not paused)
    assert config["reliable_zstd"] == (profile == "raw" and not custom)
    if custom:
        assert "mine.yaml" in cmd
    if profile == "site":
        assert nodes[1]["executable"] == "livox_custom_to_cloud"


def test_player_waits_for_both_inputs_and_resume_service(monkeypatch):
    from types import SimpleNamespace
    from elfin_trajectory_executor import d555_decompress_node as decoder

    stages = []
    client = SimpleNamespace(
        service_is_ready=lambda: len(stages) >= 2,
    )
    node = SimpleNamespace(
        inputs=["depth", "cloud"],
        count_publishers=lambda name: int(name == "depth" or bool(stages)),
        create_client=lambda *args: client,
        destroy_client=lambda client: stages.append("closed"),
        get_logger=lambda: SimpleNamespace(info=lambda msg: None),
    )

    def request(_):
        stages.append("resume")
        return SimpleNamespace(done=lambda: True, result=lambda: object())

    client.call_async = request
    monkeypatch.setattr(decoder.rclpy, "spin_once", lambda *a, **kw: stages.append("wait"))
    monkeypatch.setattr(decoder.rclpy, "spin_until_future_complete", lambda *a, **kw: None)
    decoder.D555DecompressNode.resume_when_ready(node)
    assert stages == ["wait", "wait", "resume", "closed"]
