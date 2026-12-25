#!/usr/bin/env python3
"""Run one headless MuJoCo session. Motion requires --start."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess

from luggage_description.operation_ratios import ratio_overrides


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "scripts/production/config"
SATURATION_TIMEOUT_S = 6 * 60 * 60


def residuals():
    found = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            argv = (proc / 'cmdline').read_bytes().decode(errors='replace').rstrip('\0').split('\0')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if not Path(argv[0]).name.startswith('python'):
            continue
        if (any(module in argv for module in ('luggage_newton.bridge', 'luggage_newton.sensors',
                                               'luggage_newton.operation', 'luggage_newton.physics_worker'))
                or any(arg.endswith(('/luggage_newton/physics_worker.py',
                                     '/packing_newton/devices/live.py',
                                     '/luggage_sim_runtime/joint_operation_sim_driver.py'))
                       for arg in argv[1:])):
            found.append(f"{proc.name} {' '.join(argv)}")
    return sorted(found)


def finish_owned_launch(launch, pidfile, folder, manifest):
    if launch is None:
        return
    try:
        teardown = subprocess.run(
            [str(ROOT/'scripts/stop_sim.sh'), '--owned-pgid', str(launch.pid), '--pidfile', str(pidfile)],
            capture_output=True, text=True, timeout=45.)
        (folder/'teardown.log').write_text(teardown.stdout + teardown.stderr)
        manifest['teardown_exit_code'] = teardown.returncode
        manifest['backend_exit_code'] = launch.wait(timeout=5.)
    except (OSError, subprocess.SubprocessError) as error:
        manifest.update(teardown_exit_code=1, teardown_error=str(error))
        manifest['missing'].append('owned group teardown')


def newton_entry_survey_allowed(source):
    presets = ('entry_survey_v2.json', 'entry_survey_single_sweep.json', 'entry_survey_surface.json')
    return source.resolve() in {(CONFIG / name).resolve() for name in presets}


def freeze_entry_survey_config(source, folder):
    from luggage_sim_runtime.entry_survey import EntrySurveySettings
    raw = Path(source).read_bytes()
    settings = EntrySurveySettings.from_record(json.loads(raw))
    frozen = Path(folder)/'input_entry_survey.json'
    frozen.write_bytes(raw)
    return frozen, dict(path=str(frozen), sha256=hashlib.sha256(raw).hexdigest(),
                        total_budget_s=settings.total_budget_s, max_views=settings.max_views)


def decision_destination(run, configured, campaign, enabled):
    """CampaignStorage forbids an active writer in a sibling directory."""
    run = run.resolve()
    if enabled:
        if configured or campaign:
            raise ValueError('AMBIGUOUS_POSITION_RECORDING_DESTINATION')
        return run/'position_decisions'
    if not configured:
        return None
    target = Path(configured).resolve()
    if target == run or (target.is_relative_to(run.parent) and not target.is_relative_to(run)):
        raise ValueError('POSITION_DECISIONS_WOULD_WRITE_CAMPAIGN_SIBLING')
    return target


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--evidence', required=True, type=Path)
    parser.add_argument('--build-receipt', required=True, type=Path)
    parser.add_argument('--sim-engine', choices=('mujoco',), default='mujoco')
    parser.add_argument('--domain', type=int, choices=(88,), default=88)
    parser.add_argument('--newton-assets', required=True, type=Path, help='Verified S20 asset directory')
    parser.add_argument('--newton-dt-ms', type=int, choices=(5, 10), default=10)
    parser.add_argument('--newton-clock-steps', type=int, help='Hard physics watchdog in steps')
    parser.add_argument('--newton-arm', action='store_true')
    parser.add_argument('--newton-cycle', action='store_true')
    parser.add_argument('--newton-sensors', choices=('camera', 'lidar', 'both'))
    parser.add_argument('--profile-config', type=Path)
    parser.add_argument('--start', action='store_true', help='Authorize one simulated operation')
    parser.add_argument('--sim-pickup-truth', action='store_true',
                        help='Research only. Use simulated pickup geometry and LiDAR for ULD mapping.')
    rounds = parser.add_mutually_exclusive_group()
    rounds.add_argument('--box-count', type=int, help='Bounded run. Default 1.')
    rounds.add_argument('--until-saturation', action='store_true',
                        help='Run one capacity trial without a box cap. Requires --start --sim-pickup-truth.')
    parser.add_argument('--driver-timeout-s', type=float, help='Independent wall-clock watchdog')
    parser.add_argument('--case-disk-limit-gib', type=int, metavar='GIB', choices=range(1, 129))
    parser.add_argument('--campaign-disk-limit-gib', type=int, metavar='GIB', choices=range(1, 385))
    parser.add_argument('--campaign-root', type=Path)
    parser.add_argument('--min-support-ratio', type=float)
    parser.add_argument('--post-place-min-coverage-ratio', type=float)
    parser.add_argument('--newton-attachment-config', type=Path)
    parser.add_argument('--entry-survey-config', type=Path)
    parser.add_argument('--record-position-decisions', action='store_true')
    args = parser.parse_args(argv)
    from luggage_planning.joint_operation.collection_diagnostics import diagnostic_roots
    try:
        campaign, configured = diagnostic_roots()
        args.position_decisions = decision_destination(args.evidence, configured, campaign,
                                                      args.record_position_decisions)
    except ValueError as error:
        parser.error(str(error))
    if args.campaign_root is not None:
        args.campaign_root = args.campaign_root.resolve()
        if args.campaign_root not in args.evidence.resolve().parents:
            parser.error('--evidence must be a descendant of --campaign-root')
    if args.until_saturation:
        if not args.start or not args.sim_pickup_truth or args.newton_sensors not in (None, 'both'):
            parser.error('--until-saturation requires --start --sim-pickup-truth and both sensors')
        args.newton_arm = args.newton_cycle = True
        args.newton_sensors = 'both'
        if args.driver_timeout_s is None:
            args.driver_timeout_s = SATURATION_TIMEOUT_S
        if args.newton_clock_steps is None:
            args.newton_clock_steps = SATURATION_TIMEOUT_S * 1000 // args.newton_dt_ms
    elif args.box_count is None:
        args.box_count = 1
    elif not args.start or args.box_count < 1:
        parser.error('--box-count requires --start and a positive count')
    if args.driver_timeout_s is not None:
        if not args.start or not math.isfinite(args.driver_timeout_s) or args.driver_timeout_s <= 0:
            parser.error('--driver-timeout-s requires --start and a finite positive timeout')
    if args.newton_cycle and not args.newton_arm:
        parser.error('--newton-cycle requires --newton-arm')
    if args.newton_sensors and not args.newton_cycle:
        parser.error('Sensors require the controlled cargo cycle')
    if args.start and args.newton_sensors != 'both':
        parser.error('--start requires --newton-sensors both')
    if not args.start and (args.sim_pickup_truth or args.newton_attachment_config or args.entry_survey_config):
        parser.error('Pickup truth, attachment policy and entry survey require --start')
    if args.entry_survey_config and not newton_entry_survey_allowed(args.entry_survey_config):
        parser.error('Entry survey requires a packaged V2, single-sweep or surface preset')
    if args.profile_config and args.profile_config.resolve() != (CONFIG/'observed_cpp_vertical.yaml').resolve():
        parser.error('MuJoCo uses observed_cpp_vertical.yaml')
    try:
        ratios = ratio_overrides(args.min_support_ratio, args.post_place_min_coverage_ratio)
    except ValueError as error:
        parser.error(str(error))
    if ratios and not args.newton_sensors:
        parser.error('Ratio overrides require the sensor pipeline')
    if args.newton_clock_steps is None or args.newton_clock_steps < 1:
        parser.error('A positive --newton-clock-steps watchdog is required')
    if not args.until_saturation:
        limit = 40000 if args.newton_cycle else 10000
        if args.start:
            limit = (600_000 // args.newton_dt_ms) * args.box_count
        if args.newton_clock_steps > limit:
            parser.error(f'--newton-clock-steps exceeds the bounded session limit of {limit}')
    return args


def main(argv=None):
    args = parse_args(argv)
    from newton_clock import run
    return run(ROOT, args, residuals, finish_owned_launch)


if __name__ == '__main__':
    raise SystemExit(main())
