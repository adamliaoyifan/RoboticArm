import os
import pty
import runpy
import shlex
import subprocess
from pathlib import Path

import pytest
from launch import LaunchContext

PACKAGE = Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE.parents[1] / "scripts" / "record.sh"


def preview(directory, *args):
    output = subprocess.check_output(
        [str(SCRIPT), *args, "-o", str(directory), "-n", "case one", "--dry-run"], text=True)
    return [shlex.split(line) for line in output.splitlines()]


def terminal_preview(directory, answers, *args):
    master, slave = pty.openpty()
    try:
        os.write(master, answers.encode())
        return subprocess.check_output(
            [str(SCRIPT), *args, "--dry-run", "-o", str(directory), "-n", "session"],
            stdin=slave, timeout=12, text=True)
    finally:
        os.close(slave)
        os.close(master)


def test_menu_round_trip_and_details(tmp_path):
    output = terminal_preview(tmp_path, "\n\nd 1\n\n\n", "--note", "一次预演")
    assert "一次预演" in output and "sensor_msgs/msg/CameraInfo · best_effort" in output
    assert "/luggage/semantic/" not in output
    command = shlex.split(output.splitlines()[-1])
    assert command[:3] == ["ros2", "bag", "record"]
    assert "/livox/lidar/zstd" in command and "/camera/d555/color/camera_info" in command
    assert not list(tmp_path.iterdir())


def test_event_menu_cancel_and_confirm(tmp_path):
    output = terminal_preview(tmp_path, "\n\nb\nq\n", "event")
    assert "已取消" in output and "Continuous" not in output
    assert not list(tmp_path.iterdir())
    output = terminal_preview(tmp_path, "\n\n\n", "event")
    assert "launch none" in output
    config = (tmp_path / "session" / "recorder.yaml").read_text()
    assert "/livox/lidar/zstd" in config and "/camera/d555/color/camera_info" in config


def test_menu_recovers_from_existing_directory(tmp_path):
    (tmp_path / "session").mkdir()
    output = terminal_preview(tmp_path, "\n\n\n\nn\nrenamed\n\n")
    assert "输出目录已存在" in output and str(tmp_path / "renamed") in output.splitlines()[-1]


def site_recorder(monkeypatch, launch):
    bag = runpy.run_path(str(PACKAGE / "launch/record_site.launch.py"))["_bag"]
    monkeypatch.setitem(bag.__globals__, "get_package_share_directory", lambda _: str(PACKAGE))
    monkeypatch.setitem(bag.__globals__, "TimerAction", lambda actions, **kw: actions[0])
    monkeypatch.setitem(bag.__globals__, "ExecuteProcess", lambda cmd, **kw: cmd)
    context = LaunchContext()
    context.launch_configurations.update(
        record="true", bag_qos="", bag_delay_s="5", bag_full="false", compress_rgbd="true")
    context.launch_configurations.update(arg.split(":=", 1) for arg in launch if ":=" in arg)
    return bag(context)[-1]


def test_local_sensor_selection_reaches_site_recorder(tmp_path, monkeypatch):
    cmd, = preview(tmp_path, "site", "pendant", "--joints", "n", "--topics", "native",
                   "--storage", "mcap", "--note", "箱子 01")
    assert {"publish_joint_states:=false", "compress_rgbd:=false", "publish_raw:=true",
            "xfer_format:=0"} <= set(cmd)
    record = site_recorder(monkeypatch, cmd)
    assert record[record.index("-s") + 1] == "mcap"
    assert "/camera/d555/color/camera_info" in record
    assert "/camera/d555/aligned_depth_to_color/camera_info" in record
    assert "/livox/lidar" in record
    assert "--regex" not in record and "--exclude-regex" not in record
    assert not list(tmp_path.iterdir())


def test_site_explicit_list_and_legacy_default(tmp_path, monkeypatch):
    direct, = preview(tmp_path, "site", "real", "--joints", "y", "--topics", "joint_states,mask")
    assert "publish_joint_states:=true" in direct
    record = site_recorder(monkeypatch, direct)
    assert {"/joint_states", "/luggage/semantic/mask"} <= set(record)
    assert "/livox/lidar" not in record and "--exclude-regex" not in record
    legacy, = preview(tmp_path, "site", "pendant")
    assert "--regex" in site_recorder(monkeypatch, legacy)
    everything, = preview(tmp_path, "site", "pendant", "--topics", "all")
    assert "-a" in site_recorder(monkeypatch, everything)


def test_case_and_continuous_honor_selection(tmp_path):
    *_, case = preview(tmp_path, "case", "--topics", "native")
    assert "/camera/d555/color/image_raw" in case
    assert "/luggage/semantic/mask" not in case
    *_, everything = preview(tmp_path, "case", "--topics", "all")
    assert "-a" in everything and "--disable-keyboard-controls" in everything
    direct, = preview(tmp_path, "continuous", "--topics", "pick", "--note", "垂直放置")
    assert "/luggage/semantic/mask" in direct
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("args", [
    ("site", "real", "--topics", "raw"),
    ("site", "real", "--attach"),
    ("site", "--attach", "--joints", "y"),
    ("site", "--attach", "execution_backend:=servo_j"),
    ("site", "--attach", "--", "record_mode:=real"),
    ("site", "--", "--attach"),
    ("site", "pendant", "--joints", "maybe"),
    ("case", "--topics", "livox_custom"),
    ("case", "--topics", "depth_zstd"),
])
def test_invalid_selections_do_not_launch(tmp_path, args):
    with pytest.raises(subprocess.CalledProcessError):
        preview(tmp_path, *args)
