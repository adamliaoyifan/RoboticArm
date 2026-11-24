"""Synthetic real-CLI controls for shared assets and conditional case admission."""
import argparse
from datetime import datetime, timedelta
import json
from pathlib import Path
import subprocess
import sys

from shared_assets import inventory, sha


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=False)

    def save(name, value):
        path = folder / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(value, indent=2) + '\n')
        return path

    asset = folder / 'asset.bin'
    asset.write_bytes(b'synthetic asset')
    link = folder / 'asset_link'
    link.symlink_to(asset)
    receipt = save('asset_receipt.json', dict(links=[dict(link=str(link), target=str(asset), files=inventory(asset))]))
    groups = ['control-' + str(i) for i in range(36)]
    t1 = save('T1.json', dict(passed=True, expected_case_ids=['synthetic-case']))
    t2 = save('T2.json', dict(passed=True, groups=[dict(id=g, verdict='pass') for g in groups]))
    rehearsal = save('rehearsal.json', dict(outcome='STARTUP_READY'))
    source = save('protected.json', dict(identity='synthetic'))
    release = folder / 'release.json'
    cases = [dict(id='coverage1', box_count=1, predecessors=[], evidence=str(folder/'coverage1')),
             dict(id='original3', box_count=3, predecessors=['coverage1'], evidence=str(folder/'original3')),
             dict(id='seed0', box_count=10, predecessors=['original3'], allow_bounded_stop=True, evidence=str(folder/'seed0')),
             dict(id='seed1', box_count=10, predecessors=['seed0'], allow_bounded_stop=True, evidence=str(folder/'seed1')),
             dict(id='capacity30', box_count=30, predecessors=['seed0'], evidence=str(folder/'capacity30'))]
    bundle = save('bundle.json', dict(protected_files={str(source): sha(source)},
        workspace=str(Path.cwd()), cwd=str(Path.cwd()), evaluation=str(folder/'evaluation'),
        product_revision=subprocess.check_output(['git','rev-parse','HEAD'], text=True).strip(),
        reviews_live_release=str(release), expected_case_ids=['synthetic-case'], mechanism_group_ids=groups,
        asset_receipt=str(receipt), rehearsal_summary=str(rehearsal), cases=cases,
        main_owner_result=str(folder/'owner_result.json'),
        resources=dict(minimum_free_disk_bytes=0, minimum_available_memory_bytes=0,
                       campaign_disk_limit_bytes=2**30)))

    def authorize(age_s=0):
        save('release.json', dict(authority_role='reviews', live_authorized=True,
            bundle_sha256=sha(bundle), asset_receipt_sha256=sha(receipt), rehearsal_sha256=sha(rehearsal),
            rehearsal_finished_at=(datetime.now().astimezone()-timedelta(seconds=age_s)).isoformat(),
            reports={s:dict(path=str(p),sha256=sha(p)) for s,p in [('T1',t1),('T2',t2)]}))

    rows = []
    def check(name, case, code=0, reason=None, live=True):
        argv = [sys.executable,str(Path(__file__).with_name('case_gate.py')),
                '--bundle',str(bundle),'--check-only']
        if live:
            argv += ['--live','--case',case]
        process = subprocess.run(argv,capture_output=True,text=True,timeout=20)
        save(name+'.json',dict(argv=argv,exit_code=process.returncode,stdout=process.stdout,stderr=process.stderr))
        value = json.loads(process.stdout)
        assert process.returncode == code and value['passed'] is (code==0), (name,value,process.stderr)
        if reason:
            assert value['reason'].startswith(reason), (name,value)
        rows.append(dict(id=name,passed=True,expected_exit=code,expected_reason=reason))

    def predecessor(case, *, full=True, capture=True):
        count = case['box_count'] if full else 2
        outcome = 'FULL_CYCLE_PASS' if full else 'INCOMPLETE'
        run = save(case['id']+'/manifest.json',dict(capture_complete=capture,missing=[],residuals_after=[],
            box_count=case['box_count'],outcome=outcome))
        driver = save(case['id']+'/driver/manifest.json',dict(capture_complete=capture,
            completed_boxes=[dict(index=i+1,success=True) for i in range(count)],
            stop_classification=None if full else 'search_incomplete'))
        save('evaluation/audits/'+case['id']+'/summary.json',dict(
            identities={str(p):sha(p) for p in (run,driver)},audits=dict(
                timing_report=dict(exit_code=0,result={}),
                failure_window=dict(exit_code=0,result=dict(verdict='not_evaluated',reasons=['NO_REFUSED_STAGE_REACHED'])),
                lidar_evidence=dict(exit_code=0,result=dict(verdict='PASS',complete=True)))))

    check('healthy_offline',None,live=False)
    check('missing_release','coverage1',2,'INDEPENDENT_LIVE_RELEASE_MISSING')
    authorize()
    check('healthy_first_case','coverage1')
    link.unlink()
    check('missing_asset_link',None,2,'SHARED_LINK_MISSING',live=False)
    link.symlink_to(asset)
    asset.unlink()
    check('missing_asset_target',None,2,'SHARED_ASSET_MISSING',live=False)
    asset.write_bytes(b'synthetic asset changed')
    check('changed_asset',None,2,'SHARED_ASSET_CONTENT_DRIFT',live=False)
    asset.write_bytes(b'synthetic asset')
    other=folder/'other.bin';other.write_bytes(asset.read_bytes())
    link.unlink();link.symlink_to(other)
    check('retargeted_asset',None,2,'SHARED_LINK_RETARGETED',live=False)
    link.unlink();link.symlink_to(asset)
    authorize(age_s=3601)
    check('stale_rehearsal','coverage1',2,'REHEARSAL_STALE')
    authorize()
    entry=folder/'entry_rehearsal'
    data=json.loads(bundle.read_text());data['entry_rehearsal']=str(entry)
    bundle.write_text(json.dumps(data));authorize()
    check('missing_entry_rehearsal','coverage1',2,'ENTRY_REHEARSAL_MISSING')
    identity=save('entry_rehearsal/identity.json',dict(inputs='synthetic'))
    data['rehearsal_identity_sha256']=sha(identity);bundle.write_text(json.dumps(data));authorize()
    save('entry_rehearsal/summary.json',dict(outcome='STARTUP_READY',scored_units=0,
         attempts=[dict(evidence=str(entry/'attempt01'))]))
    save('entry_rehearsal/attempt01/manifest.json',dict(outcome='STARTUP_READY',capture_complete=True,
         missing=[],residuals_after=[],start_authorized=False,finished_at=datetime.now().astimezone().isoformat()))
    check('healthy_entry_rehearsal','coverage1')
    save('entry_rehearsal/identity.json',dict(inputs='changed'))
    check('entry_identity_drift','coverage1',2,'ENTRY_REHEARSAL_INVALID')
    save('entry_rehearsal/identity.json',dict(inputs='synthetic'))
    save('entry_rehearsal/summary.json',dict(outcome='STARTUP_READY',scored_units=1))
    check('entry_scored_work_rejected','coverage1',2,'ENTRY_REHEARSAL_INVALID')
    save('entry_rehearsal/summary.json',dict(outcome='STARTUP_READY',scored_units=0,
         attempts=[dict(evidence=str(entry/'attempt01'))]))
    check('missing_predecessor','original3',2,'PREDECESSOR_MISSING')
    predecessor(cases[0],full=False)
    check('failed_predecessor','original3',2,'PREDECESSOR_PRODUCT_GATE_FAILED')
    predecessor(cases[0],capture=False)
    check('incomplete_capture','original3',2,'PREDECESSOR_CAPTURE_INCOMPLETE')
    predecessor(cases[0])
    check('healthy_original3_admission','original3')
    predecessor(cases[1]);predecessor(cases[2],full=False)
    check('bounded_seed_proceeds_to_distinct_seed','seed1')
    check('capacity_ten_required','capacity30',2,'CAPACITY_SEED0_TEN_REQUIRED')
    predecessor(cases[2])
    save('owner_result.json',dict(verdict='BLOCKED',cases=[]))
    check('capacity_owner_required','capacity30',2,'CAPACITY_MAIN_OWNER_REQUIRED')
    save('owner_result.json',dict(verdict='PASS',cases=[{}]*5))
    check('healthy_capacity_admission','capacity30')
    summary=save('evaluation/audits/coverage1/summary.json',dict(identities={},audits={}))
    check('audit_identity_drift','original3',2,'AUDITED_CASE_CHANGED')
    predecessor(cases[0])
    state=json.loads(summary.read_text());state['audits']['lidar_evidence']['exit_code']=1
    summary.write_text(json.dumps(state))
    check('failed_official_audit','original3',2,'PREDECESSOR_AUDIT_FAILED')
    save('summary.json',dict(passed=True,synthetic=True,live_launched=False,controls=rows))
    print(json.dumps(dict(passed=True,controls=len(rows),live_launched=False)))


if __name__ == '__main__':
    main()
