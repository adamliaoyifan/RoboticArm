"""Exercise driver decisions and real dry-run session with inert ROS ports."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from harness import suction_fakes as fakes
from luggage_planning.pick.suction_pick_session import SessionConfig


def load_driver():
    path = Path(__file__).parents[1] / "scripts/hardware_pick_driver.py"
    spec = importlib.util.spec_from_file_location("hardware_dry_run_driver", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def driver_fixture(module, *, dry_run=True, skip_observe=False,
                   observe_pose="pickup_observe"):
    calls, logs = [], []
    candidates = [fakes.make_candidate("C001_001", 1)]
    detection = fakes.make_detection(candidates)
    box = object()
    response = NS(success=True, luggage=[box], message="ok")
    logger = NS(**{name: logs.append for name in ("warn", "warning", "info", "error")})
    driver = NS(
        _args=NS(dry_run=dry_run, skip_observe=skip_observe,
                 observe_pose=observe_pose, settle_sec=0., detect_only=False,
                 plan_only=False, dry_run_count=2, ready_timeout=1., use_vacuum=True),
        _group=object(), _typed=None,
        get_logger=lambda: logger,
        create_subscription=lambda *args, **kwargs: object(),
        wait_graph=lambda: (True, "ready"),
        goto_observe=lambda: (calls.append("move") or (True, "observed", None)),
        detect_until_authorized=lambda: NS(authorized=True, box=box,
            decision=NS(action="authorize", reason="measured", attempts=1)),
        detect=lambda: (calls.append("detect") or response),
        _detection_view=lambda value: detection,
        _log_detection=lambda *args: None,
        _load_contact_model=lambda: object(),
        _session_config=lambda model: SessionConfig(
            dry_run=dry_run, dry_run_count=2,
            contact_model_version=1, contact_model_hash="abc123"),
        vacuum=lambda *args: calls.append("vacuum"),
    )
    return driver, calls, logs, response, detection


@pytest.mark.parametrize("skip_observe,observe_pose", [
    (False, "pickup_observe"), (False, "current"), (True, "pickup_observe"),
])
def test_dry_run_uses_real_session_without_motion(skip_observe, observe_pose):
    module = load_driver()
    driver, calls, logs, _, _ = driver_fixture(
        module, skip_observe=skip_observe, observe_pose=observe_pose)
    assert module.HardwarePickDriver.run(driver) == 0
    assert calls == ["detect", "detect"]
    assert any("dry run complete" in line for line in logs)


def test_normal_mode_still_moves_to_observe_before_detect_refusal():
    module = load_driver()
    driver, calls, _, _, _ = driver_fixture(module, dry_run=False)
    driver.detect_until_authorized = lambda: NS(authorized=False,
        decision=NS(action="refuse", reason="missing", attempts=1), detect_reason="missing")
    assert module.HardwarePickDriver.run(driver) == 3
    assert calls == ["move"]


def test_dry_run_authorization_refusal_never_moves():
    module = load_driver()
    driver, calls, _, _, _ = driver_fixture(module)
    driver.detect_until_authorized = lambda: NS(authorized=False,
        decision=NS(action="refuse", reason="missing", attempts=1), detect_reason="missing")
    assert module.HardwarePickDriver.run(driver) == 3
    assert calls == []


@pytest.mark.parametrize("response", [None, NS(success=False, luggage=[object()], message="bad"),
                                      NS(success=True, luggage=[], message="empty")])
def test_dry_run_detection_failure_does_not_report_success(response):
    module = load_driver()
    driver, calls, _, _, _ = driver_fixture(module)
    driver.detect = lambda: (calls.append("detect") or response)
    assert module.HardwarePickDriver.run(driver) == 3
    assert calls == ["detect"]


def test_detection_port_converts_the_measured_message():
    module = load_driver()
    driver, calls, _, response, detection = driver_fixture(module)
    converted = []
    driver._detection_view = lambda box: (converted.append(box) or detection)
    ports = module.RosPickSessionPorts(driver, driver)
    assert ports.detect() is detection
    assert converted == [response.luggage[0]]
    assert calls == ["detect"]


@pytest.mark.parametrize("typed", [False, True])
def test_dry_run_readiness_only_requires_detection(typed):
    module = load_driver()
    driver, _, _, _, _ = driver_fixture(module)
    driver._detect, driver._goto = object(), object()
    driver._typed = NS(_build=object(), _vacuum=object()) if typed else None
    seen = []
    driver._wait_ready = lambda client, name, kind, deadline, timeout: (
        seen.append(name) or name == "DetectLuggage")
    assert module.HardwarePickDriver.wait_graph(driver)[0] is True
    assert seen == ["DetectLuggage"]


def test_dry_run_trace_preserves_candidate_quality():
    module = load_driver()
    driver, _, _, _, detection = driver_fixture(module)
    ports = module.RosPickSessionPorts(driver, driver)
    result = module.PickSession(ports, driver._session_config(None)).run_dry_run()
    rows = [row["payload"] for row in result.trace if row["name"] == "dry_run_candidate"]
    assert len(rows) == 2
    candidate = detection.candidates[0]
    for row in rows:
        for key in ("score", "valid_coverage", "p95_residual", "boundary_clearance"):
            assert row[key] == getattr(candidate, key)
