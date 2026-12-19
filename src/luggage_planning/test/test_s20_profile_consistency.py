"""S20 planning derivatives, CPS command parameters and simulation timing."""

import math
from pathlib import Path
import re

import pytest
import yaml

from elfin_trajectory_executor import waypoint_profile as profile
from luggage_planning.motion import trajectory_timing as timing


def test_hardware_derivative_limits_and_command_parameters():
    requested = profile.safe_waypoint_profile(60., 60., 60., [120.]*6, [80.]*6)
    assert requested == (18., 20.)
    assert timing.hardware_joint_limits() == tuple(map(math.radians, requested))
    assert timing.cartesian_joint_limits(1., 1., use_sim_time=False) == timing.hardware_joint_limits()
    # A smaller derivative scaling doesn't set the CPS command acceleration.
    assert timing.hardware_joint_limits(.2, .1) == (1.57 * .2, 3.14 * .1)
    lower = profile.safe_waypoint_profile(60., 60., 60., [120.]*6, [22.5]*6)
    assert lower == (17., 18.)
    path = timing.time_parameterize_cartesian(
        [[0.]*6, [1.] + [0.]*5], 1., 1., use_sim_time=False, command_profile_deg=lower)
    assert path.v_max == math.radians(17.)
    assert path.a_max == path.a_decel == math.radians(18.)
    assert path.v_peak <= path.v_max
    assert all(abs(value) <= path.a_max for knot in path.accelerations_rad for value in knot)


@pytest.mark.parametrize("command", [(18., 18.), (0., 0.), (math.nan, 20.)])
def test_reject_unusable_effective_command(command):
    with pytest.raises(ValueError):
        timing.hardware_joint_limits(command_profile_deg=command)


def test_simulation_and_unlabelled_replay_retain_prior_timing():
    points = [[0.]*6, [1.]+[0.]*5]
    simulated = timing.time_parameterize_cartesian(points, 1., .1, use_sim_time=True)
    assert simulated == timing.time_parameterize_cartesian(points, 1., .1)
    assert simulated.v_max == math.radians(60.)
    assert simulated.a_max == .1 * 3.14
    assert simulated.a_decel == math.radians(20.)


def test_configured_defaults_fit_s20_profile():
    planning = Path(__file__).resolve().parents[1]
    executor = planning.parents[1] / "deployment_ws/src/elfin_trajectory_executor"
    config = yaml.safe_load((executor / "config/executor.yaml").read_text())
    params = next(iter(config.values()))["ros__parameters"]
    pick = (planning / "launch/hardware_pick.launch.py").read_text()
    recording = (executor / "launch/record_site.launch.py").read_text()
    real = (executor / "launch/jazzy_real.launch.py").read_text()
    for name, limit in (("default_velocity_deg", 18.), ("max_velocity_deg", 18.),
                        ("command_acceleration_deg", 20.)):
        assert params[name] == limit
        assert f'"{name}": "{limit}"' in pick
        assert f'"{name}": {limit}' in recording
        match = re.search(rf'"{name}",\s+default_value="([.0-9]+)"', real)
        assert match and 0 < float(match.group(1)) <= limit
