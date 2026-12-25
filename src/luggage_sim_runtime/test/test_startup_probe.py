"""Offline stage sequencing, service polling and archived scene binding."""
import pytest

from luggage_sim_runtime.startup_probe import (
    DEFAULT_STAGE_DEADLINE,
    STAGE_TIMEOUT_REASON,
    STAGES,
    cell_binding,
    run_stages,
    wait_for_service,
)


class FakeClock:
    """Monotonic clock advanced only by the code under test."""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds


def _deadlines(**overrides):
    out = dict(DEFAULT_STAGE_DEADLINE)
    out.update(overrides)
    return out


def _always(value):
    return lambda: value


def _checks(**overrides):
    checks = {stage: _always(True) for stage in STAGES}
    checks.update(overrides)
    return checks


def test_all_stages_ok_reports_ok():
    result = run_stages(_checks(), _deadlines(), poll_sec=0)
    assert result.ok
    assert result.reason == "ok"
    assert [s.stage for s in result.stages] == [
        "robot_description", "controller_manager", "controllers_active", "joint_states"]


@pytest.mark.parametrize("stage", STAGES)
def test_each_stage_timeout_maps_to_its_own_reason(stage, monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr("time.sleep", clock.sleep)
    result = run_stages(_checks(**{stage: _always(False)}), _deadlines(),
                        clock=clock, poll_sec=0.2, global_deadline_sec=1e6)
    assert not result.ok
    assert result.reason == STAGE_TIMEOUT_REASON[stage]
    assert result.stages[-1].stage == stage


def test_late_but_successful_stage_does_not_shorten_the_next_deadline(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr("time.sleep", clock.sleep)
    result = run_stages(
        _checks(robot_description=lambda: clock() >= 25., controller_manager=lambda: clock() >= 35.),
        _deadlines(robot_description=30., controller_manager=20.),
        clock=clock, poll_sec=0.2, global_deadline_sec=1e6)
    assert result.ok, result.reason
    assert result.as_dict()["stage_durations_sec"]["controller_manager"] == pytest.approx(10., abs=.5)


def test_stage_deadline_is_not_consumed_by_a_slow_predecessor(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr("time.sleep", clock.sleep)
    result = run_stages(
        _checks(robot_description=lambda: clock() >= 25., controller_manager=_always(False)),
        _deadlines(robot_description=30., controller_manager=20.),
        clock=clock, poll_sec=0.2, global_deadline_sec=1e6)
    assert result.reason == "controller_manager_service_absent"
    assert result.elapsed_sec == pytest.approx(45., abs=.5)


def test_abort_wins_over_a_pending_stage(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr("time.sleep", clock.sleep)
    result = run_stages(_checks(controller_manager=_always(False)),
                        _deadlines(), clock=clock, poll_sec=0.2,
                        abort=lambda: "launch_died", global_deadline_sec=1e6)
    assert not result.ok
    assert result.reason == "launch_died"


def test_global_timeout_is_reported_distinctly(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr("time.sleep", clock.sleep)
    result = run_stages(_checks(controllers_active=_always(False)),
                        _deadlines(controllers_active=1e6), clock=clock,
                        poll_sec=0.2, global_deadline_sec=10.0)
    assert result.reason == "startup_global_timeout"


def test_watchdog_returns_true_once_the_service_appears():
    clock = FakeClock()
    seen = {"n": 0}

    def available():
        seen["n"] += 1
        return seen["n"] > 3

    ok = wait_for_service(available, timeout_sec=10.0, poll_sec=0.25,
                          clock=clock, sleep=clock.sleep)
    assert ok


def test_watchdog_times_out_when_the_service_stays_unavailable():
    clock = FakeClock()
    ok = wait_for_service(lambda: False, timeout_sec=5.0, poll_sec=0.25,
                          clock=clock, sleep=clock.sleep)
    assert not ok
    assert clock() >= 5.0


def test_watchdog_does_not_poll_past_its_deadline():
    clock = FakeClock()
    calls = {"n": 0}

    def never():
        calls["n"] += 1
        return False

    wait_for_service(never, timeout_sec=1.0, poll_sec=0.25, clock=clock,
                     sleep=clock.sleep)
    # 4 polls inside the window plus the one final re-check after it.
    assert calls["n"] <= 6


@pytest.mark.parametrize('stale', [None, 'identity', 'capture'])
def test_offline_scene_binding_checks_archived_revisions(tmp_path, stale):
    import yaml
    from luggage_description.runtime_identity import scene_revision_from_path

    description = tmp_path/'luggage_description/share/luggage_description/config'
    planning = tmp_path/'luggage_planning/share/luggage_planning/config'
    description.mkdir(parents=True)
    planning.mkdir(parents=True)
    scene = description/'scene_tf_deploy.yaml'
    scene.write_text('scene: archived\n')
    revision = scene_revision_from_path(scene)
    poses = description/'robot_poses.sim_deploy.yaml'
    poses.write_text(yaml.safe_dump(dict(
        identity=dict(scene_revision='old' if stale == 'identity' else revision),
        poses=dict(pickup_observe_sim=dict(scene_revision_at_capture='old' if stale == 'capture' else revision)))))
    (planning/'atlas_runtime_deploy_sim.yaml').touch()
    binding = cell_binding(tmp_path)
    assert binding['scene_file_revision'] == revision
    assert binding['bound'] is (stale is None)
