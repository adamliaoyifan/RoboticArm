import os
from pathlib import Path
import shlex
import subprocess

import pytest

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"


@pytest.mark.parametrize("mode", ["continuous", "request", "event"])
def test_case_preview_keeps_pickup_inputs_and_only_event_requests_detection(tmp_path, mode):
    preview = subprocess.check_output(
        [str(SCRIPTS / "record_perception_case.sh"), "-o", str(tmp_path), "-n", "case",
         "--dry-run"], text=True, env=dict(os.environ, PICKUP_MODE=mode))
    _, _, graph, record, *requests = map(shlex.split, preview.splitlines())
    assert f"pickup_mode:={mode}" in graph
    assert {"/camera/d555/color/camera_info", "/camera/d555/aligned_depth_to_color/camera_info",
            "/luggage/pickup_window", "/luggage/perception/detection_frame"} <= set(record)
    assert requests == ([["ros2", "service", "call", "/luggage_detector/detect_luggage",
                          "luggage_msgs/srv/DetectLuggage", "{}"]] if mode == "event" else [])
    assert not list(tmp_path.iterdir())


# The first probe sees the frame only under Publishers. Wait for its subscription.
STUB = """#!/usr/bin/python3
import os
from pathlib import Path
import signal
import sys
import time

args = sys.argv[1:]
if args[:2] == ['topic', 'info']:
    print("Publisher count: 1")
elif args[:2] == ['node', 'info']:
    assert args[2] == '/rosbag2_recorder'
    if not Path("case").exists():
        sys.exit(1)
    print("/rosbag2_recorder\\n  Subscribers:\\n    /luggage/pickup_window: std_msgs/msg/String")
    if Path('first').exists():
        print("    /luggage/perception/detection_frame: luggage_msgs/msg/DetectionFrame")
        Path('ready').touch()
    Path('first').touch()
    print("  Publishers:\\n    /luggage/perception/detection_frame: luggage_msgs/msg/DetectionFrame")
elif args[:2] == ['service', 'call']:
    assert args[2:] == ['/luggage_detector/detect_luggage', 'luggage_msgs/srv/DetectLuggage', '{}']
    assert Path('ready').exists()
    Path('request').touch(exist_ok=False)
    print("success=" + os.environ['SUCCESS'])
else:
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    signal.alarm(6)
    if args[:2] == ['bag', 'record']:
        assert '/luggage/pickup_window' in args and '/luggage/perception/detection_frame' in args
        Path('case').mkdir()
        while not Path('request').exists():
            time.sleep(0.02)
        time.sleep(0.2)
    else:
        signal.pause()
"""


@pytest.mark.parametrize("success", [True, False])
def test_event_waits_for_recorder_and_requires_positive_observation(tmp_path, success):
    ros = tmp_path / "ros2"
    ros.write_text(STUB)
    ros.chmod(0o755)
    (tmp_path / "scripts").mkdir()
    (tmp_path / "scripts/hardware_pick.sh").symlink_to(ros)
    (tmp_path / "config").mkdir()
    (tmp_path / "config/MID360s_config.json").touch()
    run = subprocess.run(["bash", "-eu", "-o", "pipefail", "-c", """
        prepare_ros() { :; }
        pgrep() { return 1; }
        fail() { echo "$*" >&2; exit 2; }
        profile() { /usr/bin/python3 -m elfin_trajectory_executor.record_profiles "$@"; }
        DEPLOY=$PWD OUT_DIR=$PWD BAG_PATH=$PWD/case BAG_NAME=case DURATION=0
        TOPICS=tf NOTE=example PICKUP_MODE=event ROS_DOMAIN_ID=183 DRY=0
        selected=(/tf)
        cmd=(ros2 bag record -o "$BAG_PATH" /tf)
        source "$1"
    """, "case-test", str(SCRIPTS / "recording/case.bash")],
        cwd=tmp_path, capture_output=True, text=True, timeout=10,
        env=dict(os.environ, PATH=f"{tmp_path}:/usr/bin:/bin", SUCCESS=str(success),
                 PYTHONPATH=str(SCRIPTS.parent / "src/elfin_trajectory_executor")))
    assert (tmp_path / "request").exists(), (run.stdout, run.stderr)
    assert (run.returncode == 0) == success, (run.stdout, run.stderr)
    assert (tmp_path / "case_logs/observation.log").read_text().strip() == f"success={success}"
    assert (tmp_path / "case/notes.yaml").exists() == success
    assert (tmp_path / "index.tsv").exists() == success
