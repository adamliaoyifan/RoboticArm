#!/usr/bin/env python3
"""Rehearse the production simulation under a wall-clock budget, without motion.

The one-shot simulation.py owns capture and teardown. This coordinator only
retries the documented pre-scoring URDF/controller-manager symptom after its
evidence is durable. Run via production/run.sh; it grants no product retries.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]


def read_json(path):
    return json.loads(path.read_text())


def input_identity(args):
    """Build sources and coordinator inputs; full install/deps proof stays in CP0/1."""
    receipt = read_json(args.build_receipt)
    if receipt.get('passed') is not True or not receipt.get('source_after'):
        raise ValueError('PASSING_BUILD_WITH_SOURCE_IDENTITY_REQUIRED')
    expected = {ROOT / name: digest for name, digest in receipt['source_after'].items()}
    if receipt.get('packages'):
        current = {p for row in receipt['packages']
                   for p in (ROOT / row.split()[1]).rglob('*')
                   if p.is_file() and p.suffix != '.pyc'
                   and not {'__pycache__', '.pytest_cache'} & set(p.parts)}
        if current != set(expected):
            raise ValueError('SOURCE_SET_CHANGED_SINCE_BUILD')
    paths = set(expected) | {args.build_receipt, args.profile_config,
                             args.semantic_deps / 'DEPLOYED.json'}
    from luggage_planning.deploy.ranker_launch import simulation_ranker
    selection = simulation_ranker(args.profile_config, args.position_ranker, args.policy_weights)
    if selection.policy_weights:
        weights = Path(selection.policy_weights)
        paths.update((weights, weights.with_name('model.json')))
    paths.update(Path(__file__).parent.rglob('*.py'))
    paths = {p.resolve() for p in paths if '__pycache__' not in p.parts}
    identity = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
    if any(identity[str(p.resolve())] != digest for p, digest in expected.items()):
        raise ValueError('SOURCE_CHANGED_SINCE_BUILD')
    return identity


def attempt_command(args, folder):
    # Deliberate allowlist: no --start, scored-work flags or arbitrary argv tail.
    command = [sys.executable, str(Path(__file__).with_name('simulation.py')),
               '--evidence', str(folder), '--semantic-deps', str(args.semantic_deps),
               '--build-receipt', str(args.build_receipt),
               '--profile-config', str(args.profile_config), '--domain', str(args.domain),
               '--occupancy-backend', args.occupancy_backend,
               '--observation-sources', args.observation_sources, '--capture-suction-inputs']
    if getattr(args, 'record_position_decisions', False):
        command.append('--record-position-decisions')
    if args.position_ranker is not None:
        command.extend(['--position-ranker', args.position_ranker])
    if args.policy_weights is not None:
        command.extend(['--policy-weights', args.policy_weights])
    return command


def run_attempt(command, log, remaining, cleanup_s):
    with log.open('w') as stream:
        process = subprocess.Popen(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
        try:
            return process.wait(timeout=remaining), None
        except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
            reason = ('WALL_TIME_EXHAUSTED' if isinstance(error, subprocess.TimeoutExpired)
                      else 'INTERRUPTED')
            # Interrupt only our runner, allowing its finally block to preserve
            # capture and stop its owned stack. Never kill a foreign process group.
            process.send_signal(signal.SIGINT)
            try:
                return process.wait(timeout=cleanup_s), reason
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                # The owned runner's cleanup is unproven. Its pidfile/evidence
                # remain for owner review; never start another attempt here.
                return process.returncode, 'CLEANUP_INCOMPLETE'


def classify_attempt(folder, returncode):
    manifest = read_json(folder / 'manifest.json')
    stages = manifest.get('stages', [])
    audit = manifest.get('suction_input_capture', {}).get('audit', {})
    if (manifest.get('start_authorized') is not False or manifest.get('three_box') is not False
            or any(s.get('stage') == 'driver' for s in stages)
            or audit.get('selected_count', 0) != 0):
        return 'SCORED_WORK_DETECTED'
    if manifest.get('residuals_after') != []:
        return 'RESIDUALS_OR_MISSING_TEARDOWN'
    if manifest.get('capture_complete') is not True or manifest.get('missing') != []:
        return 'INCOMPLETE_CAPTURE'
    if returncode == 0 and manifest.get('outcome') == 'STARTUP_READY':
        return 'STARTUP_READY'
    if manifest.get('outcome') != 'INCOMPLETE':
        return 'UNRELATED_STARTUP_FAILURE'
    probe = read_json(folder / 'startup/controller_manager/result.json')
    log_path = folder / 'launch.log'
    log = log_path.read_text(errors='replace') if log_path.is_file() else ''
    # The repaired reader already shares bounded discovery/read retries. A
    # terminal refusal is evidence to repair, not the historical unbounded
    # future signature that could justify another unchanged-artifact launch.
    if ('URDF_READ outcome=' in log and 'URDF_READ outcome=URDF_RECEIVED' not in log):
        return 'URDF_READER_REFUSED'
    if (returncode != 0
            and probe.get('outcome', {}).get('reason') == 'CONTROLLER_MANAGER_SERVICE_UNAVAILABLE'
            and 'connected to service!!' in log and 'Received URDF' not in log):
        return 'RETRYABLE_URDF_STARTUP_SYMPTOM'
    return 'UNRELATED_STARTUP_FAILURE'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', required=True, type=Path)
    parser.add_argument('--semantic-deps', required=True, type=Path)
    parser.add_argument('--build-receipt', required=True, type=Path)
    parser.add_argument('--profile-config', required=True, type=Path)
    parser.add_argument('--record-position-decisions', action='store_true',
                        help='Keep a bounded decision journal inside this simulation run')
    parser.add_argument('--position-ranker', choices=('native', 'learned', 'hybrid'))
    parser.add_argument('--policy-weights', help='Absolute model.safetensors path for learned or hybrid ordering')
    parser.add_argument('--wall-time-s', required=True, type=float)
    parser.add_argument('--cleanup-time-s', default=90., type=float)
    parser.add_argument('--domain', default=7, type=int)
    parser.add_argument('--occupancy-backend', default='observer', choices=('observer', 'grid_g'))
    parser.add_argument('--observation-sources', default='rgbd', choices=('rgbd', 'lidar', 'rgbd_lidar'))
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.wall_time_s, args.cleanup_time_s)):
        parser.error('wall and cleanup time must be finite and positive')
    for field in ('evidence', 'semantic_deps', 'build_receipt', 'profile_config'):
        setattr(args, field, getattr(args, field).resolve())
    try:
        args.evidence.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error('FRESH_EVIDENCE_DIRECTORY_REQUIRED')
    started = time.monotonic()
    deadline = started + args.wall_time_s
    summary = dict(outcome='INCOMPLETE', reason='WALL_TIME_EXHAUSTED',
                   wall_time_s=args.wall_time_s, cleanup_time_s=args.cleanup_time_s,
                   attempts=[], scored_units=0)

    def write():
        summary['elapsed_s'] = time.monotonic() - started
        summary['attempt_count'] = len(summary['attempts'])
        summary['ready_count'] = sum(a['reason'] == 'STARTUP_READY' for a in summary['attempts'])
        summary['failed_attempt_count'] = summary['attempt_count'] - summary['ready_count']
        (args.evidence / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')

    try:
        frozen = input_identity(args)
        (args.evidence / 'identity.json').write_text(json.dumps(frozen, indent=2) + '\n')
        while time.monotonic() < deadline:
            if input_identity(args) != frozen:
                summary['reason'] = 'ARTIFACT_DRIFT'
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            index = len(summary['attempts']) + 1
            folder = args.evidence / ('attempt%02d' % index)
            command = attempt_command(args, folder)
            record = dict(command=command, evidence=str(folder), reason='RUNNING')
            summary['attempts'].append(record)
            write()
            begin = time.monotonic()
            code, stop = run_attempt(command, args.evidence / ('attempt%02d.log' % index),
                                     remaining, args.cleanup_time_s)
            record.update(exit_code=code, elapsed_s=time.monotonic() - begin)
            try:
                reason = classify_attempt(folder, code)
            except (OSError, ValueError, TypeError, AttributeError) as error:
                reason = 'INVALID_ATTEMPT_EVIDENCE'
                record['evidence_error'] = str(error)
            if reason == 'SCORED_WORK_DETECTED':
                summary['scored_units'] = None
            try:
                if input_identity(args) != frozen:
                    reason = 'ARTIFACT_DRIFT'
            except (OSError, ValueError, TypeError, AttributeError) as error:
                reason = 'ARTIFACT_DRIFT'
                record['identity_error'] = str(error)
            record['reason'] = stop or reason
            summary['reason'] = record['reason']
            if stop or reason != 'RETRYABLE_URDF_STARTUP_SYMPTOM':
                if not stop and reason == 'STARTUP_READY':
                    summary['outcome'] = 'STARTUP_READY'
                break
            write()
            summary['reason'] = 'WALL_TIME_EXHAUSTED'
    except (OSError, ValueError, TypeError, AttributeError) as error:
        summary.update(reason='INVALID_OR_CHANGED_INPUT', error=str(error))
    finally:
        write()
    print(json.dumps(summary))
    return 0 if summary['outcome'] == 'STARTUP_READY' else 1


if __name__ == '__main__':
    raise SystemExit(main())
