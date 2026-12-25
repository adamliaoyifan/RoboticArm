"""Offline driver and sensor timing controls. No executor or ROS graph."""
import json
from types import SimpleNamespace

import pytest

from luggage_sim_runtime.driver_command import client_command, newton_driver_command
from luggage_sim_runtime.sensor_window_progress import (
    FAILURE_SENSOR_TOPICS, SensorWindowProgress, wait_for_window)
from test_operation_sim_driver import driver_module


def feed(progress, seconds):
    for second in seconds:
        progress.clock(second * 10**9)
        for topic in FAILURE_SENSOR_TOPICS:
            progress.add(topic, second * 10**9)


@pytest.mark.parametrize('wake,complete', [(24., True), (25., True), (25.000001, False), (26., False)])
def test_driver_records_actual_wakeup_even_when_streams_are_complete(monkeypatch, wake, complete):
    driver = driver_module()
    command = newton_driver_command('/operation', start=True, box_count=None)
    args = driver.parse_args(command[2:])
    progress = SensorWindowProgress()
    feed(progress, [0])
    now = [100.]
    records = {}

    def overrun(delay):
        assert delay == .05
        now[0] += wake
        feed(progress, range(1, 6))

    def timed(*args):
        return wait_for_window(*args, step=overrun, clock=lambda: now[0])

    monkeypatch.setattr(driver, 'wait_for_window', timed)
    host = SimpleNamespace(args=args, sensor_window_progress=progress, record=records.__setitem__)
    result = driver.OperationSimDriver.hold_failure_capture(host)
    assert json.loads(records['failure_capture_wait.json']) == result
    assert result['complete'] is complete
    assert all(row['complete'] for row in result['topics'].values())
    assert result['wall_budget_s'] == 25.
    assert result['started_monotonic_s'] == 100.
    assert result['finished_monotonic_s'] == 100. + wake
    assert result['elapsed_wall_s'] == now[0] - 100.


def test_zero_budget_still_records_the_first_snapshot_time():
    progress = SensorWindowProgress()
    feed(progress, range(6))
    result = wait_for_window(progress, 0, 5., 0., clock=iter([1., 1.25]).__next__)
    assert result['wall_budget_s'] == 0.
    assert result['elapsed_wall_s'] == .25
    assert result['complete'] is False


def test_coverage_itself_can_overrun_before_the_first_sleep():
    progress = SensorWindowProgress()
    feed(progress, range(6))
    result = wait_for_window(progress, 0, 5., 25., clock=iter([1., 27.]).__next__)
    assert not result['complete'] and result['elapsed_wall_s'] == 26.


@pytest.mark.parametrize('times', [[-1., 2.], [1., float('inf')], [1., float('nan')], [2., 1.],
                                   [1., 3., 2.], [None, 4.], [0., True]])
def test_bad_monotonic_clock_cannot_qualify(times):
    with pytest.raises(ValueError, match='INVALID_FAILURE_WAIT_CLOCK'):
        wait_for_window(SensorWindowProgress(), 0, 5., 25.,
                        clock=iter(times).__next__, step=lambda delay: None)


@pytest.mark.parametrize('budget', [None, -1., False, float('inf'), float('nan'), '25'])
def test_invalid_budget_rejected_even_with_ready_streams(budget):
    progress = SensorWindowProgress()
    feed(progress, range(6))
    with pytest.raises(ValueError, match='INVALID_FAILURE_HOLD'):
        wait_for_window(progress, 0, 5., budget)


@pytest.mark.parametrize('hold', [0., 1., 24., 26., 60., float('inf'), float('nan')])
def test_saturation_hold_cannot_be_reconfigured(hold):
    with pytest.raises(ValueError):
        client_command('/operation', '/driver', box_count=None, start=True, failure_hold_s=hold)
    with pytest.raises(SystemExit):
        driver_module().parse_args(['--run-dir', '/operation', '--evidence', '/driver', '--start',
                                    '--until-saturation', '--failure-hold-s', str(hold)])


@pytest.mark.parametrize('extra', [['--failure-hold-s', '25'], ['--failure-hold-s=25'], ['--failure', '25']])
def test_duplicate_saturation_hold_is_ambiguous(extra):
    command = newton_driver_command('/operation', start=True, box_count=None)
    with pytest.raises(SystemExit):
        driver_module().parse_args(command[2:] + extra)


def test_bounded_diagnostics_keep_their_configurable_hold():
    command = client_command('/operation', '/driver', start=True, box_count=3, failure_hold_s=12.)
    assert driver_module().parse_args(command[2:]).failure_hold_s == 12.
