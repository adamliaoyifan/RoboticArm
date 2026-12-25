#!/usr/bin/env python3
"""Check one MuJoCo startup under a wall deadline without authorizing motion.

The simulation runner owns capture and teardown. Recheck its sealed readiness
receipt and bind the controller, driver and launch records to this attempt.
"""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

from accept_simulation import evaluate, read, require
from luggage_newton import assets
from luggage_newton.operation import resolved_configuration
from luggage_planning.joint_operation.box_ledger import BoxLedger
from luggage_sim_runtime.driver_command import newton_driver_command
from luggage_sim_runtime.supervision import driver_facts
from run_signals import RunSignals
import simulation
from simulation_receipt import RECEIPT, SEAL, atomic_json, digest, valid_receipt

ROOT = Path(__file__).resolve().parents[2]
INPUT_ERRORS = (OSError, ValueError, TypeError, AttributeError, KeyError, IndexError,
                RuntimeError, OverflowError, EOFError)


def input_identity(args):
    """Verify the build source set and asset package before and after the run."""
    receipt = read(args.build_receipt)
    require(receipt.get('passed') is True and receipt.get('source_after')
            and receipt.get('revision') and receipt.get('newton'),
            'PASSING_BUILD_WITH_SOURCE_IDENTITY_REQUIRED')
    expected = {ROOT / name: sha for name, sha in receipt['source_after'].items()}
    if receipt.get('packages'):
        current = {p for row in receipt['packages']
                   for p in (ROOT / row.split()[1]).rglob('*')
                   if p.is_file() and p.suffix != '.pyc'
                   and not {'__pycache__', '.pytest_cache'} & set(p.parts)}
        require(current == set(expected), 'SOURCE_SET_CHANGED_SINCE_BUILD')
    paths = set(expected) | {args.build_receipt, args.profile_config}
    paths.update((ROOT/'scripts/production').rglob('*.py'))
    identity = {str(p): digest(p) for p in sorted(paths)}
    require(all(identity[str(p)] == sha for p, sha in expected.items()), 'SOURCE_CHANGED_SINCE_BUILD')
    identity[str(args.newton_assets/assets.MANIFEST)] = assets.require_release(
        args.newton_assets, receipt['newton_assets_sha256'])
    return identity


def attempt_command(args, folder):
    # Construct the entire argument list here. The caller cannot append a workload.
    return [sys.executable, str(ROOT/'scripts/production/simulation.py'),
            '--domain', str(args.domain), '--newton-arm', '--newton-cycle', '--newton-sensors', 'both',
            '--newton-assets', str(args.newton_assets), '--newton-clock-steps', str(args.newton_clock_steps),
            '--evidence', str(folder), '--build-receipt', str(args.build_receipt),
            '--profile-config', str(args.profile_config)]


def run_attempt(command, log, deadline, cleanup_s):
    with log.open('x') as stream, RunSignals() as signals:
        if time.monotonic() >= deadline:
            return None, 'WALL_TIME_EXHAUSTED'
        process = subprocess.Popen(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
        try:
            return signals.wait(process, max(0., deadline - time.monotonic())), None
        except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
            reason = ('WALL_TIME_EXHAUSTED' if isinstance(error, subprocess.TimeoutExpired)
                      else 'INTERRUPTED')
            # Interrupt only our runner, allowing its finally block to preserve
            # capture and stop its owned stack. Never kill a foreign process group.
            process.send_signal(signal.SIGINT)
            try:
                return process.wait(timeout=cleanup_s), reason
            except (subprocess.TimeoutExpired, KeyboardInterrupt):
                process.kill()
                process.wait()
                # The owned runner's cleanup is unproven. Its pidfile/evidence
                # remain for owner review; never start another attempt here.
                return process.returncode, 'CLEANUP_INCOMPLETE'


def check_session(args, folder, manifest):
    build = read(args.build_receipt)
    require(manifest['engine'] == 'mujoco' and manifest['domain'] == args.domain
            and manifest['sensors'] == 'both' and manifest['stage'] == '12'
            and manifest['size_source'] == 'measured' and manifest['box_count'] == 1
            and manifest['session_budget']['boxes'] == 0
            and 0 < manifest['steps'] <= args.newton_clock_steps, 'UNEXPECTED_SESSION')
    require(manifest['revision'] == build['revision']
            and manifest['build_sha256'] == digest(args.build_receipt)
            and manifest['profile_sha256'] == digest(args.profile_config)
            and manifest['asset_schema'] == assets.SCHEMA and manifest['release'] == assets.RELEASE
            and manifest['newton_assets_sha256'] == build['newton_assets_sha256'], 'INPUT_MISMATCH')
    command = manifest['command']
    require(command[:4] == ['/usr/bin/python3', '-u', '-m', 'luggage_newton.bridge']
            and command[5:] == [str(folder), str(args.newton_assets), build['newton']['python'],
                                str(manifest['dt_ms']), str(args.newton_clock_steps),
                                'mujoco', 'cycle', 'off', 'both', 'observe', '1'],
            'BACKEND_COMMAND_MISMATCH')


def check_driver(args, folder, manifest, facts):
    runtime = folder/'operation'
    driver = manifest['driver']
    require(driver['command'] == newton_driver_command(runtime, start=False)
            and (folder/'driver_terminal').is_file(), 'DRIVER_COMMAND_MISMATCH')
    result = driver_facts(facts, driver['exit_code'], start=False)
    require(result == manifest['operation'] == read(folder/'operation.json')
            and result['status'] == 'STARTUP_READY' and facts['capture_complete'] is True and not result['reason']
            and not result['stop_classification'] and facts['replay_possible'] is True
            and facts['size_source'] == 'measured'
            and [(s['stage'], s['outcome']) for s in facts['stages']] == [('readiness', 'pass')],
            'DRIVER_MISMATCH')
    launch = read(runtime/'launch.json')
    config = resolved_configuration(args.profile_config, runtime)
    require(launch['engine'] == 'mujoco' and launch['startup_authorizes_motion'] is False
            and launch['resolved'] == dict(config)
            and manifest['operation_config_sha256'] == config.digest, 'LAUNCH_MISMATCH')
    ready = read(runtime/'driver/readiness.json')
    admission = read(folder/'startup_admission.json')
    require(admission == manifest['startup_admission'] and admission['ok'] is True
            and math.isfinite(admission['elapsed_s']) and admission['elapsed_s'] >= 0
            and admission == dict(ready['controllers'], elapsed_s=admission['elapsed_s'])
            and ready['ready_monotonic_s'] == driver.get('ready_monotonic_s', ready['ready_monotonic_s'])
            and ready['map_source'] == 'observed-only' and ready['sensors'] == ['depth', 'info', 'rgb'],
            'STARTUP_MISMATCH')


def classify_attempt(args, folder, returncode):
    require(not folder.is_symlink(), 'FOREIGN_ATTEMPT')
    manifest = read(folder/'manifest.json')
    audit = manifest.get('suction_input_capture', {}).get('audit', {})
    if (manifest.get('start_authorized') is not False or manifest.get('until_saturation')
            or manifest.get('three_box') or audit.get('selected_count', 0) != 0
            or any(s.get('stage') == 'driver' for s in manifest.get('stages', []))
            or '--start' in manifest.get('driver', {}).get('command', [])):
        return 'SCORED_WORK_DETECTED'
    if (manifest.get('residuals_after') != [] or manifest.get('teardown_exit_code') != 0
            or manifest.get('teardown_error')):
        return 'RESIDUALS_OR_MISSING_TEARDOWN'
    if (manifest.get('capture_complete') is not True or manifest.get('replay_possible') is not True
            or manifest.get('missing') != []):
        return 'INCOMPLETE_CAPTURE'
    if (returncode != 0 or manifest.get('outcome') != 'STARTUP_READY' or manifest.get('first_failure')
            or manifest.get('failure') or (folder/'failure.json').exists()
            or manifest.get('backend_exit_code') != 0):
        return 'UNRELATED_STARTUP_FAILURE'
    check_session(args, folder, manifest)
    runtime = folder/'operation'
    facts = read(runtime/'driver/manifest.json')
    if (facts['cycles'] != [] or facts['completed_boxes'] != [] or facts.get('until_saturation')
            or facts['arrival_ledger'] != BoxLedger().report() or any(runtime.rglob('*goal.cdr'))
            or any((runtime/'execution').glob('*')) or (folder/'vacuum.jsonl').stat().st_size):
        return 'SCORED_WORK_DETECTED'
    check_driver(args, folder, manifest, facts)
    receipt = read(folder/RECEIPT)
    pin = digest(folder/SEAL)
    require(receipt['mode'] == 'ready' and valid_receipt(receipt, manifest, pin, returncode)
            and receipt == evaluate(folder, manifest, expected=pin), 'UNVERIFIED_READINESS_RECEIPT')
    return 'STARTUP_READY'


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--evidence', required=True, type=Path)
    parser.add_argument('--build-receipt', required=True, type=Path)
    parser.add_argument('--newton-assets', required=True, type=Path)
    parser.add_argument('--newton-clock-steps', required=True, type=int)
    parser.add_argument('--profile-config', type=Path, default=simulation.CONFIG/'observed_cpp_vertical.yaml')
    parser.add_argument('--wall-time-s', required=True, type=float)
    parser.add_argument('--cleanup-time-s', default=90., type=float)
    parser.add_argument('--domain', default=88, type=int)
    args = parser.parse_args(argv)
    if not all(math.isfinite(v) and v > 0 for v in (args.wall_time_s, args.cleanup_time_s)):
        parser.error('wall and cleanup time must be finite and positive')
    for field in ('evidence', 'newton_assets', 'build_receipt', 'profile_config'):
        setattr(args, field, getattr(args, field).resolve())
    simulation.parse_args(attempt_command(args, args.evidence/'attempt01')[2:])
    try:
        args.evidence.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error('FRESH_EVIDENCE_DIRECTORY_REQUIRED')
    return args


def main(argv=None):
    args = parse_args(argv)
    started = time.monotonic()
    deadline = started + args.wall_time_s
    summary = dict(outcome='INCOMPLETE', reason='WALL_TIME_EXHAUSTED',
                   wall_time_s=args.wall_time_s, cleanup_time_s=args.cleanup_time_s,
                   attempts=[], scored_units=0)

    def write():
        summary['elapsed_s'] = time.monotonic() - started
        summary['attempt_count'] = len(summary['attempts'])
        summary['ready_count'] = int(summary['outcome'] == 'STARTUP_READY')
        summary['failed_attempt_count'] = summary['attempt_count'] - summary['ready_count']
        atomic_json(args.evidence/'summary.json', summary)

    try:
        frozen = input_identity(args)
        atomic_json(args.evidence/'identity.json', frozen)
        folder = args.evidence/'attempt01'
        command = attempt_command(args, folder)
        if time.monotonic() < deadline:
            record = dict(command=command, evidence=str(folder), reason='RUNNING')
            summary['attempts'].append(record)
            write()
            begin = time.monotonic()
            code, stop = run_attempt(command, args.evidence/'attempt01.log', deadline, args.cleanup_time_s)
            record.update(exit_code=code, elapsed_s=time.monotonic() - begin)
            try:
                reason = classify_attempt(args, folder, code)
            except INPUT_ERRORS as error:
                reason = 'INVALID_ATTEMPT_EVIDENCE'
                record['evidence_error'] = str(error)
            if reason == 'SCORED_WORK_DETECTED':
                summary['scored_units'] = None
            try:
                if input_identity(args) != frozen:
                    reason = 'ARTIFACT_DRIFT'
            except INPUT_ERRORS as error:
                reason = 'ARTIFACT_DRIFT'
                record['identity_error'] = str(error)
            if reason == 'STARTUP_READY' and time.monotonic() >= deadline:
                reason = 'WALL_TIME_EXHAUSTED'
            record['reason'] = summary['reason'] = stop or reason
            if summary['reason'] == 'STARTUP_READY':
                summary['outcome'] = 'STARTUP_READY'
    except (KeyboardInterrupt, *INPUT_ERRORS) as error:
        if isinstance(error, KeyboardInterrupt):
            reason = 'INTERRUPTED'
        elif summary['attempts']:
            reason = 'RUNNER_ERROR'
        else:
            reason = 'INVALID_OR_CHANGED_INPUT'
        summary.update(reason=reason, error=str(error))
        if summary['attempts']:
            summary['attempts'][0]['reason'] = reason
    finally:
        write()
    print(json.dumps(summary))
    return 0 if summary['outcome'] == 'STARTUP_READY' else 1


if __name__ == '__main__':
    raise SystemExit(main())
