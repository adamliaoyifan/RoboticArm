"""Synthetic controls through the real read-only dispatch-check CLI; no sim."""
import argparse
import json
from pathlib import Path
import subprocess

from verify_dispatch import sha


def save(p, x):
    p.write_text(json.dumps(x, indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    ws = '/home/adamliao/.cache/elfin-entry-survey-20261125'
    revision = subprocess.check_output(['git','-C',ws,'rev-parse','HEAD'],text=True).strip()
    payload, assets, semantic = out/'payload.txt',out/'assets.json',out/'DEPLOYED.json'
    payload.write_text('frozen synthetic input\n')
    save(assets,dict(links=[]));save(semantic,dict(files={}))
    ready = out/'attempt01';ready.mkdir()
    summary,identity,manifest = out/'summary.json',out/'identity.json',ready/'manifest.json'
    save(summary,dict(outcome='STARTUP_READY',scored_units=0,
        attempts=[dict(reason='STARTUP_READY',evidence=str(ready))]))
    save(identity,{'synthetic':'not production facts'})
    healthy_manifest=dict(start_authorized=False,outcome='STARTUP_READY',capture_complete=True,
                          missing=[],residuals_after=[])
    save(manifest,healthy_manifest)
    bundle_path,release_path=out/'bundle.json',out/'release.json'
    bundle=dict(schema='uld-entry-survey-dispatch-v1',workspace=ws,product_revision=revision,
                protected_files={str(payload):sha(payload)},asset_receipt=str(assets),
                semantic_receipt=str(semantic),reviews_live_release=str(release_path),
                rehearsal_summary=str(summary))
    save(bundle_path,bundle)
    healthy_release=dict(authority_role='reviews',live_authorized=True,bundle_sha256=sha(bundle_path),
        product_revision=revision,scope='one-unscored-entry-survey',independent_of_implementation=True,
        evaluator_may_issue_release=False,rehearsal_sha256=sha(summary),
        rehearsal_identity_sha256=sha(identity),rehearsal_manifest_sha256=sha(manifest))
    rows=[]

    def check(name,code,reason=None,live=False):
        command=['/usr/bin/python3',str(Path(__file__).with_name('verify_dispatch.py')),
                 '--bundle',str(bundle_path)]+(['--live'] if live else [])
        r=subprocess.run(command,capture_output=True,text=True)
        result=json.loads(r.stdout)
        passed=(r.returncode==code and result.get('passed')==(code==0)
                and (reason is None or result.get('reason','').startswith(reason)))
        row=dict(id=name,argv=command,exit_code=r.returncode,stdout=r.stdout,stderr=r.stderr,
                 expected_exit=code,expected_reason=reason,passed=passed)
        save(out/(name+'.json'),row);rows.append(row)
    check('preflight_healthy',0)
    check('release_absent',2,'INDEPENDENT_LIVE_RELEASE_MISSING',True)
    save(release_path,healthy_release)
    check('live_healthy_synthetic',0,live=True)
    save(release_path,{**healthy_release,'bundle_sha256':'0'*64})
    check('release_wrong_bundle',2,'INDEPENDENT_LIVE_RELEASE_INVALID',True)
    save(release_path,healthy_release)
    payload.write_text('drift\n')
    check('protected_drift',2,'PROTECTED_INPUT_DRIFT:')
    payload.write_text('frozen synthetic input\n')
    save(release_path,{**healthy_release,'rehearsal_sha256':'0'*64})
    check('rehearsal_wrong_hash',2,'REHEARSAL_IDENTITY_MISMATCH',True)
    save(manifest,{**healthy_manifest,'residuals_after':['synthetic residual']})
    save(release_path,{**healthy_release,'rehearsal_manifest_sha256':sha(manifest)})
    check('rehearsal_residual',2,'REHEARSAL_CHILD_NOT_READY',True)
    passed=all(r['passed'] for r in rows)
    save(out/'controls_summary.json',dict(passed=passed,controls=len(rows),results=rows,
        scope='synthetic CLI controls only; no production release, rehearsal or motion'))
    print(json.dumps(dict(passed=passed,controls=len(rows))))
    return 0 if passed else 1


if __name__=='__main__':
    raise SystemExit(main())
