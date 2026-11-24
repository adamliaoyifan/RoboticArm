"""Engineering producer for a new deployment generation; never overwrite a freeze."""
import json
from pathlib import Path
import subprocess

from shared_assets import sha, verify

BASE = Path(__file__).resolve().parent
PRIMARY = BASE.parents[4]
OLD = PRIMARY / 'docs/status/evidence/g12_control_completion/20261124'


def save(path, value):
    with path.open('x') as stream:
        stream.write(json.dumps(value, indent=2) + '\n')


def main():
    if (BASE/'dispatch_bundle.json').exists():
        raise ValueError('FREEZE_EXISTS_USE_NEW_GENERATION')
    old = json.loads((OLD/'dispatch_bundle.json').read_text())
    workspace = Path(old['workspace'])
    for name, expected in old['protected_files'].items():
        assert sha(name) == expected, name
    verify(json.loads((BASE/'asset_receipt.json').read_text()))
    assert json.loads((BASE/'install.json').read_text())['passed'] is True
    assert len(json.loads((BASE/'install.json').read_text())['checks']) == 291
    assert json.loads((BASE/'gate_controls02/summary.json').read_text())['passed'] is True
    rehearsal = BASE/'engineering_rehearsal'
    summary = json.loads((rehearsal/'summary.json').read_text())
    assert summary['outcome'] == 'STARTUP_READY' and summary['scored_units'] == 0
    attempt = json.loads((rehearsal/'attempt01/manifest.json').read_text())
    assert attempt['capture_complete'] and attempt['residuals_after'] == []
    plan = subprocess.check_output(['git','-C',str(PRIMARY),'rev-parse','HEAD'],text=True).strip()
    reports = {stage:dict(path=str(OLD/'claude_eval'/f'{stage}.json'),
                         sha256=sha(OLD/'claude_eval'/f'{stage}.json')) for stage in ('T1','T2')}
    reuse = dict(schema='unchanged-product-offline-reuse-v1',product_revision=old['product_revision'],
        old_bundle_sha256=sha(OLD/'dispatch_bundle.json'), old_protected_sha256=sha(OLD/'protected.sha256'),
        unchanged_old_protected_count=len(old['protected_files']), reports=reports,
        deployment_delta='Four previously absent asset links; no old protected file changed.',
        new_coverage=['137 asset files with topology/content verification','actual offline semantic construction',
                      '291 installed checks','22 real CLI gate controls','fresh STARTUP_READY'],
        limitations='No new product cycle, P1 positive gain or reliability sample; prior regression attempts remain.')
    save(BASE/'reuse_identity.json',reuse)
    frozen = dict(old['protected_files'])
    names = ['PLAN.md','shared_assets.py','consumer_probe.py','identity_gate.py','case_gate.py',
             'qualify_gates.py','freeze_bundle.py','asset_receipt.json','reuse_identity.json',
             'input_profile.yaml','original3_profile.yaml','recovery_simulation.json',
             'workload_provenance.json','install.json','consumer_probe.log','gate_controls02/summary.json']
    names += [f'seed{i}_{kind}.yaml' for i in range(3) for kind in ('profile','catalog')]
    for name in names:
        frozen[str(BASE/name)] = sha(BASE/name)
    for record in reports.values():
        frozen[record['path']] = record['sha256']
    for name in ('summary.json','identity.json','attempt01/manifest.json'):
        frozen[str(rehearsal/name)] = sha(rehearsal/name)
    run = str(workspace/'scripts/production/run.sh')
    script = lambda name: str(workspace/'scripts/production'/name)
    gate = str(BASE/'case_gate.py')
    bundle_path = str(BASE/'dispatch_bundle.json')
    evaluation = BASE/'claude_eval'
    cases = []
    for index,(identity,count) in enumerate([('coverage1',1),('original3',3),('seed0',10),
                                            ('seed1',10),('seed2',10),('capacity30',30)]):
        profile = (BASE/'input_profile.yaml' if identity=='coverage1' else
                   BASE/'original3_profile.yaml' if identity=='original3' else
                   BASE/f'{identity if identity.startswith("seed") else "seed0"}_profile.yaml')
        evidence = evaluation/identity
        argv = [run,'/usr/bin/python3',script('simulation.py'),'--evidence',str(evidence),
            '--semantic-deps',str(Path(old['semantic_receipt']).parent),
            '--build-receipt',str(OLD/'build02/manifest.json'),'--profile-config',str(profile),
            '--domain','7','--occupancy-backend','observer','--observation-sources','rgbd_lidar',
            '--map-initialization','observed-only','--start','--capture-physics','--capture-suction-inputs',
            '--pickup-recovery-config',str(BASE/'recovery_simulation.json'),
            '--driver-timeout-s',str(3600*count),'--failure-hold-s','25']
        argv += ['--three-box'] if identity=='original3' else ['--box-count',str(count)]
        previous = [] if index==0 else [cases[-1]['id']]
        if identity=='capacity30': previous = [c['id'] for c in cases]
        cases.append(dict(id=identity,box_count=count,evidence=str(evidence),argv=argv,
            profile=str(profile),timeout_s=4200*count,predecessors=previous,
            allow_bounded_stop=identity.startswith('seed') or identity=='capacity30'))
    commands = dict(verify=['/usr/bin/python3',gate,'--bundle',bundle_path,'--check-only'],
        assets=['/usr/bin/python3',str(BASE/'shared_assets.py'),'--receipt',str(BASE/'asset_receipt.json')],
        install=[run,'/usr/bin/python3',script('check_install.py'),'--output',str(evaluation/'install.json')])
    commands['rehearsal'] = json.loads((BASE/'rehearsal_command.json').read_text())['argv'][:]
    commands['rehearsal'][commands['rehearsal'].index('--evidence')+1] = str(evaluation/'rehearsal')
    for name in ('main','capacity'):
        commands[name] = [run,'/usr/bin/python3',script('qualification_campaign.py'),
            '--contract',str(BASE/f'{name}_contract.json'),'--control',str(BASE/f'{name}_control.json'),
            '--output',str(evaluation/f'{name}_owner'),'--result-json',str(evaluation/f'{name}_owner_result.json')]
    commands['audit_cases'] = {c['id']:['/usr/bin/python3',gate,'--bundle',bundle_path,'--audit-case',c['id']]
                               for c in cases}
    commands['live_entry_check'] = ['/usr/bin/python3',gate,'--bundle',bundle_path,'--live',
                                     '--case','coverage1','--check-only']
    bundle = dict(schema='g12-linked-assets-dispatch-v1',generation=3,product_revision=old['product_revision'],
        plan_revision=plan,workspace=str(workspace),cwd=str(workspace),run=run,evaluation=str(evaluation),
        protected_files=frozen,expected_case_ids=old['expected_case_ids'],
        mechanism_group_ids=old['mechanism_group_ids'],semantic_receipt=old['semantic_receipt'],
        asset_receipt=str(BASE/'asset_receipt.json'),reviews_live_release=str(BASE/'reviews_live_release.json'),
        rehearsal_summary=str(rehearsal/'summary.json'),entry_rehearsal=str(evaluation/'rehearsal'),
        rehearsal_identity_sha256=sha(rehearsal/'identity.json'),main_owner_result=str(evaluation/'main_owner_result.json'),
        resources={**old['resources'],'campaign_disk_limit_bytes':384*2**30},
        limits=dict(live_case_count=6,maximum_scored_boxes=64,scored_retries=0,total_case_wall_s=268800),
        cases=cases,commands=commands,offline_reports=reports,dispatch_ready='independent reviews release required',
        exclusions=old['exclusions'],verdict_scope='Finite functional cases and bounded prefix exploration; no reliability or physical capacity proof.')
    save(BASE/'dispatch_bundle.json',bundle)
    with (BASE/'protected.sha256').open('x') as stream:
        for path,value in sorted(frozen.items()):stream.write(value+'  '+path+'\n')
    contract_files={**frozen,bundle_path:sha(BASE/'dispatch_bundle.json'),
                    str(BASE/'protected.sha256'):sha(BASE/'protected.sha256')}
    for label,selected in [('main',cases[:5]),('capacity',cases[5:])]:
        campaign='g12-linked-assets-20261124-'+label
        rows=[]
        for c in selected:
            row=dict(id=c['id'],evidence=c['evidence'],timeout_s=c['timeout_s'],
                argv=[run,'/usr/bin/python3',gate,'--bundle',bundle_path,'--live',
                      '--case',c['id'],'--evidence',c['evidence']])
            if c['id'] in ('coverage1','original3'):row['required_completed_boxes']=c['box_count']
            rows.append(row)
        save(BASE/f'{label}_contract.json',dict(schema='qualification-campaign-v1',campaign_id=campaign,
            frozen_files=contract_files,cases=rows))
        save(BASE/f'{label}_control.json',dict(campaign_id=campaign,state='run'))
    save(BASE/'FREEZE.json',dict(schema='g12-linked-assets-freeze-v1',protected_count=len(frozen),
        product_revision=old['product_revision'],plan_revision=plan,
        hashes={name:sha(BASE/name) for name in ('dispatch_bundle.json','protected.sha256',
                                               'main_contract.json','capacity_contract.json')}))
    print(json.dumps(dict(passed=True,protected_files=len(frozen),cases=len(cases))))


if __name__=='__main__':
    main()
