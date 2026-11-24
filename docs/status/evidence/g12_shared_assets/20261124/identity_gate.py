"""Verify frozen inputs; require separate reviews release before a live child."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess


def digest(path):
    hasher = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            hasher.update(chunk)
    return hasher.hexdigest()


def verify(bundle_path, live=False):
    bundle = json.loads(bundle_path.read_text())
    for path, expected in bundle['protected_files'].items():
        if not Path(path).is_file() or digest(path) != expected:
            raise ValueError('PROTECTED_INPUT_DRIFT:'+path)
    revision = subprocess.check_output(['git', '-C', bundle['workspace'], 'rev-parse', 'HEAD'], text=True).strip()
    if revision != bundle['product_revision']:
        raise ValueError('WORKSPACE_REVISION_MISMATCH')
    if bundle.get('semantic_receipt'):
        receipt_path = Path(bundle['semantic_receipt'])
        receipt = json.loads(receipt_path.read_text())
        for name, expected in receipt['files'].items():
            dependency = receipt_path.parent/name
            if not dependency.is_file() or digest(dependency) != expected:
                raise ValueError('SEMANTIC_DEPENDENCY_DRIFT:'+name)
    if not live:
        return bundle
    release_path = Path(bundle['reviews_live_release'])
    if not release_path.is_file():
        raise ValueError('INDEPENDENT_LIVE_RELEASE_MISSING')
    release = json.loads(release_path.read_text())
    if (release.get('authority_role') != 'reviews' or release.get('live_authorized') is not True
            or release.get('bundle_sha256') != digest(bundle_path)):
        raise ValueError('INDEPENDENT_LIVE_RELEASE_INVALID')
    for stage in ('T1', 'T2'):
        record = release['reports'][stage]
        if digest(record['path']) != record['sha256']:
            raise ValueError(stage+'_REPORT_IDENTITY_MISMATCH')
        report = json.loads(Path(record['path']).read_text())
        if report.get('passed') is not True:
            raise ValueError(stage+'_NOT_PASSED')
        if stage == 'T1' and report.get('expected_case_ids') != bundle['expected_case_ids']:
            raise ValueError('T1_CASE_SET_MISMATCH')
        if stage == 'T2':
            groups = report.get('groups', [])
            if (len(groups) != 36 or {r['id'] for r in groups} != set(bundle['mechanism_group_ids'])
                    or any(r.get('verdict') != 'pass' for r in groups)):
                raise ValueError('T2_GROUPS_INCOMPLETE')
    rehearsal = json.loads(Path(bundle['rehearsal_summary']).read_text())
    if rehearsal.get('outcome') != 'STARTUP_READY':
        raise ValueError('REHEARSAL_NOT_READY')
    if shutil.disk_usage(bundle['workspace']).free < bundle['resources']['minimum_free_disk_bytes']:
        raise ValueError('INSUFFICIENT_DISK_RESERVE')
    memory = dict(line.split(':', 1) for line in Path('/proc/meminfo').read_text().splitlines())
    if int(memory['MemAvailable'].split()[0])*1024 < bundle['resources']['minimum_available_memory_bytes']:
        raise ValueError('INSUFFICIENT_MEMORY_HEADROOM')
    return bundle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', type=Path, required=True)
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--check-only', action='store_true')
    # Existing campaign owner verifies this exact evidence binding too.
    parser.add_argument('--evidence', type=Path)
    args = parser.parse_args()
    try:
        bundle = verify(args.bundle, args.live)
        if args.live and not args.check_only:
            if str(args.evidence) != bundle['coverage1_evidence']:
                raise ValueError('LIVE_EVIDENCE_BINDING_MISMATCH')
            # Preserve the owner's child PID and cancellation ownership.
            os.execv(bundle['simulation_argv'][0], bundle['simulation_argv'])
    except (ValueError, KeyError, OSError) as error:
        print(json.dumps(dict(passed=False, reason=str(error))))
        return 2
    print(json.dumps(dict(passed=True, live_checked=args.live)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
