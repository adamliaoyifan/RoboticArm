"""Synthetic official-CLI gate controls; no simulator and no production release."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from shared_assets import inventory
from verify_dispatch import sha

p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);args=p.parse_args()
r=args.output.resolve();r.mkdir(parents=True,exist_ok=False)
scripts=Path(__file__).resolve().parent
def save(name,value):
    path=r/name;path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2)+'\n');return path
w=r/'work';w.mkdir()
subprocess.run(['git','init','-q',str(w)],check=True)
(w/'scripts/production').mkdir(parents=True)
(w/'scripts/production/timing_report.py').write_text('# synthetic judge identity only\n')
subprocess.run(['git','-C',str(w),'add','.'],check=True)
subprocess.run(['git','-C',str(w),'-c','user.name=Synthetic Control','-c','user.email=control@example.invalid',
                'commit','-q','--allow-empty','-m','synthetic fixture'],check=True)
revision=subprocess.check_output(['git','-C',str(w),'rev-parse','HEAD'],text=True).strip()
asset=r/'asset';asset.write_bytes(b'fixture');link=r/'link';link.symlink_to(asset)
receipt=save('assets.json',dict(links=[dict(link=str(link),target=str(asset),files=inventory(asset))]))
semantic=save('semantic/DEPLOYED.json',dict(files={}))
protected=r/'input';protected.write_text('frozen')
attempt=save('rehearsal/attempt01/manifest.json',dict(start_authorized=False,outcome='STARTUP_READY',
    capture_complete=True,missing=[],residuals_after=[]))
identity=save('rehearsal/identity.json',dict(synthetic=True))
rehearsal=save('rehearsal/summary.json',dict(outcome='STARTUP_READY',scored_units=0,
    attempts=[dict(reason='STARTUP_READY',evidence=str(attempt.parent))]))
evaluation=r/'evaluation';evaluation.mkdir()
case=dict(id='coverage1',box_count=1,evidence=str(evaluation/'coverage1'),predecessors=[],
          allow_bounded_stop=False,disk_limit_bytes=0)
authority=save('authority.json',dict(synthetic=True,user_rule='Codex owns eng, reviews and test'))
bundle=save('bundle.json',dict(schema='current-policy-capacity-dispatch-v1',workspace=str(w),
    product_revision=revision,review_authority=dict(reviewer_agent='codex',user_decision=str(authority)),
    protected_files={str(protected):sha(protected),str(authority):sha(authority)},asset_receipt=str(receipt),
    semantic_receipt=str(semantic),reviews_live_release=str(r/'release.json'),
    rehearsal_summary=str(rehearsal),evaluation=str(evaluation),cases=[case],
    timing_judge=str(w/'scripts/production/timing_report.py'),audit_root=str(evaluation/'audits'),
    resources=dict(disk_reserve_bytes=0,memory_available_bytes=0,campaign_disk_limit_bytes=2**40)))
audit=save('offline.json',dict(passed=True,bundle_sha256=sha(bundle),synthetic=True))
release=dict(authority_role='reviews',live_authorized=True,bundle_sha256=sha(bundle),product_revision=revision,
    scope='current-policy-capacity-certification-reserve',independent_of_implementation=False,
    reviewer_is_implementer=True,reviewer_agent='codex',authority_basis_sha256=sha(authority),evaluator_may_issue_release=True,
    offline_audit=dict(path=str(audit),sha256=sha(audit)),rehearsal_sha256=sha(rehearsal),
    rehearsal_identity_sha256=sha(identity),rehearsal_manifest_sha256=sha(attempt),synthetic=True)
checks=[]
def check(name,expected=0,reason='',case_mode=False,live=True,audit_only=False):
    command=[sys.executable,str(scripts/('case_gate.py' if case_mode else 'verify_dispatch.py')),'--bundle',str(bundle)]
    if case_mode:
        command+=['--case','coverage1']
        command+=['--audit-only'] if audit_only else ['--evidence',case['evidence'],'--box-count','1','--check-only']
    elif live:command+=['--live']
    result=subprocess.run(command,text=True,capture_output=True,timeout=20)
    save(name+'.json',dict(argv=command,exit_code=result.returncode,stdout=result.stdout,stderr=result.stderr))
    value=json.loads(result.stdout)
    assert result.returncode==expected and value['passed']==(expected==0),(name,result.stdout,result.stderr)
    if reason:assert reason in value['reason'],(name,value)
    checks.append(dict(id=name,passed=True,expected_exit=expected,reason=reason))
check('offline_healthy',live=False)
check('missing_release',2,'REVIEW_LIVE_RELEASE_MISSING')
save('release.json',release);check('live_healthy');check('case_healthy',case_mode=True)
bad=dict(release,reviewer_agent='claude',evaluator_may_issue_release=True);save('release.json',bad)
check('unauthorized_other_agent_refused',2,'REVIEW_LIVE_RELEASE_INVALID')
save('release.json',dict(release,independent_of_implementation=True));check('false_independence_refused',2,'REVIEW_LIVE_RELEASE_INVALID')
save('release.json',dict(release,authority_basis_sha256='0'*64));check('wrong_authority_basis',2,'REVIEW_LIVE_RELEASE_INVALID')
save('release.json',dict(release,reviewer_is_implementer=False));check('wrong_role_disclosure',2,'REVIEW_LIVE_RELEASE_INVALID')
save('release.json',dict(release,bundle_sha256='0'*64));check('wrong_bundle',2,'REVIEW_LIVE_RELEASE_INVALID')
save('release.json',release);protected.write_text('drift')
check('input_drift',2,'PROTECTED_INPUT_DRIFT',live=False);protected.write_text('frozen')
save('offline.json',dict(passed=False,bundle_sha256=sha(bundle)))
save('release.json',dict(release,offline_audit=dict(path=str(audit),sha256=sha(audit))))
check('offline_failed',2,'REVIEW_OFFLINE_AUDIT_NOT_PASSED')
save('offline.json',dict(passed=True,bundle_sha256=sha(bundle),synthetic=True));save('release.json',release)
save('rehearsal/attempt01/manifest.json',dict(start_authorized=True,outcome='STARTUP_READY',capture_complete=True,missing=[],residuals_after=[]))
save('release.json',dict(release,rehearsal_manifest_sha256=sha(attempt)))
check('scored_rehearsal_refused',2,'REHEARSAL_CHILD_NOT_READY')
def predecessor(*,timing='complete',reference=True,outcome='FULL_CYCLE_PASS'):
    run=save('evaluation/coverage1/manifest.json',dict(capture_complete=True,missing=[],residuals_after=[],
        reference_audit=dict(complete=reference),outcome=outcome))
    driver=save('evaluation/coverage1/driver/manifest.json',dict(capture_complete=True,
        completed_boxes=[dict(index=1)] if outcome=='FULL_CYCLE_PASS' else [],stop_classification='search_incomplete'))
    report=save('evaluation/audits/coverage1/timing.json',dict(coverage=timing,box_ledger=dict(status='complete')))
    save('evaluation/audits/coverage1/identity.json',dict(**{str(p):sha(p) for p in (run,driver)},
        judge_sha256=sha(w/'scripts/production/timing_report.py'),report_sha256=sha(report)))
predecessor();check('completed_case_audit',case_mode=True,audit_only=True)
predecessor(timing='partial');check('partial_timing_refused',2,'CASE_TIMING_INCOMPLETE',case_mode=True,audit_only=True)
predecessor(reference=False);check('missing_physical_reference',2,'CASE_REFERENCE_INCOMPLETE',case_mode=True,audit_only=True)
predecessor(outcome='INCOMPLETE');check('safe_stop_not_single_success',2,'CASE_PRODUCT_GATE_FAILED',case_mode=True,audit_only=True)
predecessor();save('evaluation/audits/coverage1/timing.json',dict(coverage='complete'))
check('changed_cached_judge_result',2,'AUDIT_INPUT_CHANGED',case_mode=True,audit_only=True)
save('summary.json',dict(passed=True,synthetic=True,live_launched=False,controls=checks))
print(json.dumps(dict(passed=True,controls=len(checks),live_launched=False)))
