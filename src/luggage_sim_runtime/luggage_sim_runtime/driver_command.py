"""Build a joint simulation driver command with explicit motion authorization."""
from pathlib import Path
import sys

from luggage_sim_runtime import DEFAULT_MAP_INITIALIZATION, SIM_ENGINE
from luggage_sim_runtime.sensor_window_progress import FAILURE_HOLD_SECONDS


def require_saturation_hold(argv):
    """Require one explicit hold in both the live and recorded driver argv."""
    option = '--failure-hold-s'
    if not isinstance(argv, (tuple, list)) or not all(isinstance(arg, str) for arg in argv):
        raise ValueError('SATURATION_DRIVER_ARGV')
    # argparse accepts abbreviated long flags. Count them as possible overrides.
    matches = [(i, arg) for i, arg in enumerate(argv)
               if arg.startswith('--') and option.startswith(arg.partition('=')[0])]
    if len(matches) == 1:
        i, arg = matches[0]
        name, sep, value = arg.partition('=')
        if not sep and i + 1 < len(argv):
            value = argv[i + 1]
        if name == option and value and float(value) == FAILURE_HOLD_SECONDS:
            return
    raise ValueError(f'SATURATION_REQUIRES_ONE_HOLD {option} {FAILURE_HOLD_SECONDS}')


def client_command(run_dir, evidence, *, engine=SIM_ENGINE, start=False, three_box=False,
                   failure_hold_s=FAILURE_HOLD_SECONDS, prepick_replans=0, view_poses=None, pickup_recovery_config=None,
                   box_count=1, map_initialization=DEFAULT_MAP_INITIALIZATION, verified_empty_record=None,
                   entry_survey_config=None, entry_survey_only=False, safe_skip=False, safe_skip_control=None,
                   eval_declared_size=False, first_placement_task=None):
    """One actual installed driver, with motion authorized only by start."""
    if engine != SIM_ENGINE:
        raise ValueError('UNKNOWN_SIMULATION_ENGINE')
    if box_count is None and (not start or three_box or safe_skip):
        raise ValueError('UNTIL_SATURATION_REQUIRES_START_WITHOUT_THREE_BOX_OR_SKIP')
    from ament_index_python.packages import get_package_prefix
    driver = Path(get_package_prefix('luggage_sim_runtime')) / 'lib/luggage_sim_runtime/joint_operation_sim_driver.py'
    command = [sys.executable, str(driver), '--sim-engine', engine,
               '--run-dir', str(run_dir), '--evidence', str(evidence)]
    if map_initialization not in ('declared-empty', 'observed-only', 'verified-empty'):
        raise ValueError('UNSUPPORTED_MAP_INITIALIZATION')
    if (map_initialization == 'verified-empty') != bool(verified_empty_record):
        raise ValueError('VERIFIED_EMPTY_MODE_AND_RECORD_REQUIRED_TOGETHER')
    command.extend(['--map-initialization', map_initialization])
    if verified_empty_record:
        command.extend(['--verified-empty-record', str(verified_empty_record)])
    if entry_survey_config:
        if map_initialization not in ('observed-only', 'verified-empty'):
            raise ValueError('ENTRY_SURVEY_REQUIRES_OBSERVED_OR_VERIFIED_MAP')
        command.extend(['--entry-survey-config', str(entry_survey_config)])
    if entry_survey_only:
        if not entry_survey_config or not start or three_box or box_count != 1:
            raise ValueError('ENTRY_SURVEY_ONLY_OPTIONS_INVALID')
        command.append('--entry-survey-only')
    if start:
        command.append('--start')
        if safe_skip:command.append('--safe-skip')
        if safe_skip_control:command.extend(['--safe-skip-control',safe_skip_control])
        if box_count is None:command.append('--until-saturation')
        elif three_box:command.append('--three-box')
        elif box_count != 1:command.extend(['--box-count',str(box_count)])
        if first_placement_task and not entry_survey_only:
            command.extend(['--first-placement-task', first_placement_task])
        if eval_declared_size:command.append('--eval-declared-size')
        if pickup_recovery_config:
            command.extend(['--pickup-recovery-config',str(pickup_recovery_config)])
        command.extend(['--failure-hold-s',str(failure_hold_s),
                        '--prepick-replans',str(prepick_replans)])
    if view_poses:command.extend(['--view-poses',str(view_poses)])
    if box_count is None:
        require_saturation_hold(command)
    return command


def newton_driver_command(output, *, start, engine=SIM_ENGINE, survey=None, eval_declared_size=False, box_count=1):
    # The driver requires failure capture for capacity workloads; the hold only
    # opens its bounded sensor window after a terminal failure.
    failure_hold_s = FAILURE_HOLD_SECONDS if box_count is None or box_count > 2 else 0.
    return client_command(output, Path(output) / 'driver', engine=engine, start=start,
                          eval_declared_size=eval_declared_size, box_count=box_count,
                          failure_hold_s=failure_hold_s,
                          entry_survey_config=survey if start else None)
