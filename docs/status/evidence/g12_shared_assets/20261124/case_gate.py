"""Frozen case admission; preserve the existing campaign owner's child PID."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys

from identity_gate import digest, verify
from shared_assets import verify as verify_assets


def read(path):
    return json.loads(Path(path).read_text())


def completed(case):
    run_path = Path(case['evidence']) / 'manifest.json'
    driver_path = Path(case['evidence']) / 'driver/manifest.json'
    if not run_path.is_file() or not driver_path.is_file():
        raise ValueError('PREDECESSOR_MISSING:' + case['id'])
    run, driver = read(run_path), read(driver_path)
    if (run.get('capture_complete') is not True or run.get('missing')
            or driver.get('capture_complete') is not True or run.get('residuals_after') != []):
        raise ValueError('PREDECESSOR_CAPTURE_INCOMPLETE:' + case['id'])
    boxes = driver.get('completed_boxes')
    if not isinstance(boxes, list):
        raise ValueError('PREDECESSOR_BOXES_MISSING:' + case['id'])
    full = (run.get('outcome') in ('FULL_CYCLE_PASS', 'THREE_BOX_PASS', 'BOX_LIMIT_REACHED')
            and run.get('box_count') == case['box_count'] and len(boxes) == case['box_count'])
    bounded = (run.get('outcome') == 'INCOMPLETE' and driver.get('stop_classification') in
               ('search_incomplete', 'observation_insufficient', 'no_admissible_placement'))
    if not full and not (case.get('allow_bounded_stop') and bounded):
        raise ValueError('PREDECESSOR_PRODUCT_GATE_FAILED:' + case['id'])
    return full


def audit(bundle, case):
    folder = Path(bundle['evaluation']) / 'audits' / case['id']
    summary = folder / 'summary.json'
    evidence = Path(case['evidence'])
    run_path, driver_path = evidence / 'manifest.json', evidence / 'driver/manifest.json'
    identities = {str(path): digest(path) for path in (run_path, driver_path)}
    if summary.exists():
        result = read(summary)
        if result['identities'] != identities:
            raise ValueError('AUDITED_CASE_CHANGED:' + case['id'])
    else:
        folder.mkdir(parents=True, exist_ok=False)
        rows = {}
        for name in ('timing_report', 'failure_window', 'lidar_evidence'):
            output = folder / (name + '.json')
            argv = [bundle['run'], '/usr/bin/python3',
                    str(Path(bundle['workspace']) / 'scripts/production' / (name + '.py')),
                    '--run', str(evidence), '--output', str(output)]
            (folder / (name + '.command.json')).write_text(json.dumps(argv) + '\n')
            with (folder / (name + '.log')).open('x') as log:
                try:
                    process = subprocess.run(argv, cwd=bundle['cwd'], stdout=log,
                                             stderr=subprocess.STDOUT, timeout=900)
                    code = process.returncode
                except subprocess.TimeoutExpired:
                    code = 124
            rows[name] = dict(exit_code=code, result=read(output) if output.is_file() else None)
        result = dict(identities=identities, audits=rows)
        with summary.open('x') as stream:
            stream.write(json.dumps(result, indent=2) + '\n')
    rows = result['audits']
    if any(row['exit_code'] != 0 or row['result'] is None for row in rows.values()):
        raise ValueError('PREDECESSOR_AUDIT_FAILED:' + case['id'])
    failure = rows['failure_window']['result']
    not_applicable = (failure.get('verdict') == 'not_evaluated' and failure.get('reasons') in
                     (['NO_REFUSED_STAGE_REACHED'], ['RECOVERED_REFUSALS_ONLY']))
    if failure.get('verdict') != 'PASS' and not not_applicable:
        raise ValueError('PREDECESSOR_FAILURE_WINDOW_INCOMPLETE:' + case['id'])
    lidar = rows['lidar_evidence']['result']
    if lidar.get('complete') is not True or lidar.get('verdict') != 'PASS':
        raise ValueError('PREDECESSOR_LIDAR_INCOMPLETE:' + case['id'])


def admit(bundle_path, case_id, live):
    bundle = verify(bundle_path, live=live)
    receipt_path = Path(bundle['asset_receipt'])
    verify_assets(read(receipt_path))
    if not live:
        return bundle, None
    release = read(bundle['reviews_live_release'])
    if release.get('asset_receipt_sha256') != digest(receipt_path):
        raise ValueError('RELEASE_ASSET_BINDING_MISMATCH')
    if release.get('rehearsal_sha256') != digest(bundle['rehearsal_summary']):
        raise ValueError('RELEASE_REHEARSAL_BINDING_MISMATCH')
    case = next((row for row in bundle['cases'] if row['id'] == case_id), None)
    if case is None:
        raise ValueError('UNAUTHORIZED_CASE')
    retained = sum(path.stat().st_size for path in Path(bundle['evaluation']).rglob('*')
                   if path.is_file()) if Path(bundle['evaluation']).exists() else 0
    if retained >= bundle['resources']['campaign_disk_limit_bytes']:
        raise ValueError('CAMPAIGN_DISK_LIMIT')
    if case['id'] == 'coverage1':
        finished = release['rehearsal_finished_at']
        if bundle.get('entry_rehearsal'):
            entry = Path(bundle['entry_rehearsal'])
            if not (entry/'summary.json').is_file() or not (entry/'identity.json').is_file():
                raise ValueError('ENTRY_REHEARSAL_MISSING')
            summary = read(entry/'summary.json')
            if (summary.get('outcome') != 'STARTUP_READY' or summary.get('scored_units') != 0
                    or digest(entry/'identity.json') != bundle['rehearsal_identity_sha256']):
                raise ValueError('ENTRY_REHEARSAL_INVALID')
            attempt = read(Path(summary['attempts'][-1]['evidence'])/'manifest.json')
            if (attempt.get('outcome') != 'STARTUP_READY' or attempt.get('capture_complete') is not True
                    or attempt.get('missing') or attempt.get('residuals_after') != []
                    or attempt.get('start_authorized') is not False):
                raise ValueError('ENTRY_REHEARSAL_INVALID')
            finished = attempt['finished_at']
        age = (datetime.now().astimezone() - datetime.fromisoformat(finished)).total_seconds()
        if age < 0 or age > 3600:
            raise ValueError('REHEARSAL_STALE')
    for required in case['predecessors']:
        previous = next(row for row in bundle['cases'] if row['id'] == required)
        full = completed(previous)
        audit(bundle, previous)
        if case['id'] == 'capacity30' and required == 'seed0' and not full:
            raise ValueError('CAPACITY_SEED0_TEN_REQUIRED')
    if case['id'] == 'capacity30':
        owner = read(bundle['main_owner_result'])
        if owner.get('verdict') != 'PASS' or len(owner.get('cases', [])) != 5:
            raise ValueError('CAPACITY_MAIN_OWNER_REQUIRED')
    return bundle, case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', type=Path, required=True)
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--case')
    parser.add_argument('--evidence', type=Path)
    parser.add_argument('--audit-case')
    args = parser.parse_args()
    try:
        if args.audit_case:
            bundle = verify(args.bundle, live=False)
            case = next(row for row in bundle['cases'] if row['id'] == args.audit_case)
            audit(bundle, case)
        else:
            bundle, case = admit(args.bundle, args.case, args.live)
            if args.live and not args.check_only:
                if str(args.evidence) != case['evidence']:
                    raise ValueError('LIVE_EVIDENCE_BINDING_MISMATCH')
                os.execv(case['argv'][0], case['argv'])
    except (ValueError, KeyError, OSError, TypeError, StopIteration) as error:
        print(json.dumps(dict(passed=False, reason=str(error))))
        return 2
    print(json.dumps(dict(passed=True, live_checked=args.live)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
