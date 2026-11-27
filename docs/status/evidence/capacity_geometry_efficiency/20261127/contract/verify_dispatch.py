"""Read-only checks for this capacity dispatch; never creates a release."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

from shared_assets import verify as verify_assets


ENGINEERING_CHECKS = (
    'isolated_build', 'installed_artifact', 'installed_tests', 'layout_replay',
    'geometry_prefilter', 'scene_cache_performance', 'scene_cache_collision_controls',
)


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            value.update(chunk)
    return value.hexdigest()


def verify_engineering_gate(path, *, workspace, product_revision, protected_files=None):
    """Verify named prerequisites and every evidence byte before dispatch.

    The engineering auditor owns the numeric metric computation. This boundary
    refuses a bare aggregate boolean and binds its named results to the exact
    reviewed inputs, installed workspace and product revision.
    """
    path = Path(path)
    if not path.is_absolute() or not path.is_file():
        raise ValueError('ENGINEERING_GATE_MISSING')
    gate = json.loads(path.read_text())
    if (not isinstance(gate, dict) or not isinstance(gate.get('scope'), dict)
            or gate.get('schema') != 'capacity-geometry-engineering-gate-v1'
            or gate.get('passed') is not True
            or gate.get('workspace') != str(workspace)
            or gate.get('product_revision') != product_revision
            or gate.get('scope', {}).get('spatial_geometry_update') != 'not_evaluated'):
        raise ValueError('ENGINEERING_GATE_INVALID')
    checks = gate.get('checks', {})
    if not isinstance(checks, dict):
        raise ValueError('ENGINEERING_CHECKS_INVALID')
    for name in ENGINEERING_CHECKS:
        if not isinstance(checks.get(name), dict) or checks[name].get('passed') is not True:
            raise ValueError('ENGINEERING_CHECK_NOT_PASSED:'+name)
    inputs = gate.get('inputs')
    if not isinstance(inputs, dict) or not inputs:
        raise ValueError('ENGINEERING_INPUTS_MISSING')
    if protected_files is not None and protected_files.get(str(path)) != sha(path):
        raise ValueError('ENGINEERING_GATE_NOT_PROTECTED')
    for name, digest in inputs.items():
        source = Path(name)
        if (not source.is_absolute() or not isinstance(digest, str)
                or re.fullmatch('[0-9a-f]{64}', digest) is None):
            raise ValueError('ENGINEERING_INPUT_IDENTITY_INVALID:'+name)
        if not source.is_file() or sha(source) != digest:
            raise ValueError('ENGINEERING_INPUT_DRIFT:'+name)
        if protected_files is not None and protected_files.get(name) != digest:
            raise ValueError('ENGINEERING_INPUT_NOT_PROTECTED:'+name)
    return gate


def verify(path, *, live=False):
    bundle = json.loads(Path(path).read_text())
    if bundle['schema'] != 'current-policy-capacity-dispatch-v1':
        raise ValueError('BUNDLE_SCHEMA_INVALID')
    revision = subprocess.check_output(
        ['git', '-C', bundle['workspace'], 'rev-parse', 'HEAD'], text=True).strip()
    if revision != bundle['product_revision']:
        raise ValueError('WORKSPACE_REVISION_MISMATCH')
    if subprocess.check_output(['git','-C',bundle['workspace'],'status','--porcelain'],text=True).strip():
        raise ValueError('WORKSPACE_DIRTY')
    for name, digest in bundle['protected_files'].items():
        if not Path(name).is_file() or sha(name) != digest:
            raise ValueError('PROTECTED_INPUT_DRIFT:'+name)
    if not bundle.get('engineering_gate'):
        raise ValueError('ENGINEERING_GATE_MISSING')
    verify_engineering_gate(bundle['engineering_gate'], workspace=bundle['workspace'],
        product_revision=bundle['product_revision'], protected_files=bundle['protected_files'])
    verify_assets(json.loads(Path(bundle['asset_receipt']).read_text()))
    semantic_path = Path(bundle['semantic_receipt'])
    for name, digest in json.loads(semantic_path.read_text())['files'].items():
        if sha(semantic_path.parent/name) != digest:
            raise ValueError('SEMANTIC_DEPENDENCY_DRIFT:'+name)
    if not live:
        return bundle
    release_path = Path(bundle['reviews_live_release'])
    if not release_path.is_file():
        raise ValueError('REVIEW_LIVE_RELEASE_MISSING')
    release = json.loads(release_path.read_text())
    if (release.get('authority_role') != 'reviews' or release.get('live_authorized') is not True
            or release.get('bundle_sha256') != sha(path)
            or release.get('product_revision') != bundle['product_revision']
            or release.get('scope') != 'compact-placement-current-policy'
            or release.get('independent_of_implementation') is not False
            or release.get('reviewer_is_implementer') is not True
            or release.get('reviewer_agent') != bundle['review_authority']['reviewer_agent']
            or release.get('authority_basis_sha256') != sha(bundle['review_authority']['user_decision'])
            or release.get('evaluator_may_issue_release') is not True):
        raise ValueError('REVIEW_LIVE_RELEASE_INVALID')
    audit = release.get('offline_audit', {})
    audit_path = Path(audit.get('path', ''))
    if not audit_path.is_file() or audit.get('sha256') != sha(audit_path):
        raise ValueError('REVIEW_OFFLINE_AUDIT_MISSING')
    checked = json.loads(audit_path.read_text())
    if (checked.get('schema') != 'capacity-geometry-offline-audit-v1'
            or checked.get('passed') is not True or checked.get('bundle_sha256') != sha(path)
            or checked.get('gate_sha256') != sha(bundle['engineering_gate'])):
        raise ValueError('REVIEW_OFFLINE_AUDIT_NOT_PASSED')
    report_path = Path(bundle['rehearsal_summary'])
    if release.get('rehearsal_sha256') != sha(report_path):
        raise ValueError('REHEARSAL_IDENTITY_MISMATCH')
    report = json.loads(report_path.read_text())
    if (report.get('outcome') != 'STARTUP_READY' or report.get('scored_units') != 0
            or not report.get('attempts') or report['attempts'][-1].get('reason') != 'STARTUP_READY'):
        raise ValueError('REHEARSAL_NOT_READY')
    identity_path = report_path.parent/'identity.json'
    manifest_path = Path(report['attempts'][-1]['evidence'])/'manifest.json'
    if (release.get('rehearsal_identity_sha256') != sha(identity_path)
            or release.get('rehearsal_manifest_sha256') != sha(manifest_path)):
        raise ValueError('REHEARSAL_CHILD_IDENTITY_MISMATCH')
    manifest = json.loads(manifest_path.read_text())
    if (manifest.get('start_authorized') is not False or manifest.get('outcome') != 'STARTUP_READY'
            or manifest.get('capture_complete') is not True or manifest.get('missing') != []
            or manifest.get('residuals_after') != []):
        raise ValueError('REHEARSAL_CHILD_NOT_READY')
    return bundle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', type=Path, required=True)
    parser.add_argument('--live', action='store_true')
    args = parser.parse_args()
    try:
        bundle = verify(args.bundle, live=args.live)
    except (OSError, KeyError, ValueError, TypeError, subprocess.CalledProcessError) as error:
        print(json.dumps(dict(passed=False, reason=str(error))))
        return 2
    print(json.dumps(dict(passed=True, live_checked=args.live,
                          protected_count=len(bundle['protected_files']))))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
