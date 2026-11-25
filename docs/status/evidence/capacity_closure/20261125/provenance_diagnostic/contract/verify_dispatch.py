"""Read-only checks for this capacity dispatch; never creates a release."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

from shared_assets import verify as verify_assets


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            value.update(chunk)
    return value.hexdigest()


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
            or release.get('scope') != 'current-policy-capacity-provenance-diagnostic'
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
    if checked.get('passed') is not True or checked.get('bundle_sha256') != sha(path):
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
