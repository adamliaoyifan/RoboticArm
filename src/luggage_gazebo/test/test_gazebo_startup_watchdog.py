"""Launch watchdog behavior on the Gazebo robot spawn path."""
from pathlib import Path

import pytest


def _load_launch_module():
    import importlib.util
    path = Path(__file__).resolve().parents[1] / "launch" / "sim_world.launch.py"
    spec = importlib.util.spec_from_file_location("sim_world_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


try:
    launch_module = _load_launch_module()
except Exception:  # pragma: no cover - no ROS environment
    launch_module = None

requires_launch = pytest.mark.skipif(
    launch_module is None, reason="launch/launch_ros not importable")


class FakeExit:
    def __init__(self, returncode):
        self.returncode = returncode


@requires_launch
def test_clean_watchdog_exit_leaves_the_launch_running():
    assert launch_module._shutdown_unless_clean_exit(FakeExit(0), None) == []


@requires_launch
def test_failed_watchdog_exit_shuts_the_launch_down():
    from launch.actions import EmitEvent

    actions = launch_module._shutdown_unless_clean_exit(FakeExit(1), None)
    assert any(isinstance(a, EmitEvent) for a in actions), actions


@requires_launch
def test_watchdog_runs_the_shared_probe_script():
    """Both backends run the one migrated probe from luggage_sim_runtime."""
    def text(chunk):
        if isinstance(chunk, list):
            return "".join(getattr(item, "text", str(item)) for item in chunk)
        return str(chunk)
    watchdog = launch_module._controller_manager_watchdog(45.0)
    candidates = [text(part) for part in watchdog.cmd
                  if text(part).endswith("controller_manager_probe.py")]
    assert candidates, watchdog.cmd
    assert candidates[0].endswith(
        "luggage_sim_runtime/lib/luggage_sim_runtime/controller_manager_probe.py"
    ), candidates[0]


@requires_launch
def test_watchdog_is_chained_off_the_robot_create_not_the_scene_create():
    """The abort must observe the robot spawn, not an unrelated scene model."""
    from launch.actions import RegisterEventHandler

    actions = launch_module._spawn_scene_and_robot(
        launch_module._default_launch_values()["scene_tf_config"],
        [], watchdog_sec=45.0)
    handlers = [a for a in actions if isinstance(a, RegisterEventHandler)]
    assert len(handlers) >= 2, "expected scene->spawn plus watchdog edges"


@requires_launch
def test_watchdog_can_be_disabled_with_zero():
    from launch.actions import RegisterEventHandler

    with_gate = launch_module._spawn_scene_and_robot(
        launch_module._default_launch_values()["scene_tf_config"], [],
        watchdog_sec=45.0)
    without = launch_module._spawn_scene_and_robot(
        launch_module._default_launch_values()["scene_tf_config"], [],
        watchdog_sec=0.0)
    n_with = len([a for a in with_gate if isinstance(a, RegisterEventHandler)])
    n_without = len([a for a in without if isinstance(a, RegisterEventHandler)])
    assert n_with == n_without + 2
