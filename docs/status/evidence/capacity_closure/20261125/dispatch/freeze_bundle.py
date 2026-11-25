"""Produce this generation's concrete commands; never issue a reviews release."""
import hashlib
import json
from pathlib import Path
import subprocess
import yaml

root=Path(__file__).resolve().parent
base=root.parent
work=Path('/home/adamliao/.cache/elfin-capacity-20261125-g2')
eng=base/'engineering/g2'
evaluation=base/'claude_eval_g2'
prior=base.parents[1]/'g12_shared_assets/20261124'
semantic=Path('/home/adamliao/.cache/elfin-semantic/20261112-operation-g1')
run=str(work/'scripts/production/run.sh')
revision=subprocess.check_output(['git','-C',str(work),'rev-parse','HEAD'],text=True).strip()


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def save(path,value):
    with path.open('x') as stream:stream.write(json.dumps(value,indent=2)+'\n')


if (root/'dispatch_bundle.json').exists():raise FileExistsError('generation already frozen')
evaluation.mkdir(exist_ok=True)
profile=yaml.safe_load((base/'engineering/input_profile.yaml').read_text())
cases=[]
for name,count in [('coverage1',1),('original3',3),('seed0',30),('seed1',30),('seed2',30)]:
    p=dict(profile)
    if name!='coverage1':p['spawner']=yaml.safe_load((prior/(name+'_profile.yaml')).read_text())['spawner']
    if name.startswith('seed'):
        catalog=root/(name+'_catalog.yaml');catalog.write_bytes((prior/catalog.name).read_bytes())
        p['spawner']['box_catalog_config']=str(catalog)
    path=root/(name+'_profile.yaml');path.write_text(yaml.safe_dump(p,sort_keys=False))
    command=[run,'/usr/bin/python3',str(work/'scripts/production/simulation.py'),
        '--evidence',str(evaluation/name),'--semantic-deps',str(semantic),
        '--build-receipt',str(eng/'build_final/manifest.json'),'--profile-config',str(path),
        '--domain','7','--occupancy-backend','observer','--observation-sources','rgbd_lidar',
        '--map-initialization','observed-only','--entry-survey-config',str(root/'entry_survey.json'),
        '--pickup-recovery-config',str(root/'recovery.json'),'--start','--capture-physics',
        '--capture-suction-inputs','--failure-hold-s','25']
    command+=['--three-box'] if name=='original3' else ['--box-count',str(count)]
    predecessors=[] if name=='coverage1' else [cases[-1]['id']]
    cases.append(dict(id=name,box_count=count,evidence=str(evaluation/name),argv=command,
        predecessors=predecessors,allow_bounded_stop=name.startswith('seed'),
        timeout_s=600+2100*count+1200,disk_limit_bytes=(128 if count==30 else 64)*1024**3))
for name,source in [('entry_survey.json',work/'scripts/production/config/entry_survey_v2.json'),
                    ('recovery.json',base/'engineering/recovery.json')]:
    (root/name).write_bytes(source.read_bytes())
build=json.loads((eng/'build_final/manifest.json').read_text())
assert build['passed'] and not build['concurrent_changes']
paths={work/name for name in build['source_after']}
for directory in (work/'install-production',work/'scripts/production'):
    paths.update(p for p in directory.rglob('*') if p.is_file() and p.suffix not in ('.pyc','.pyo')
                 and not {'__pycache__','.pytest_cache'}&set(p.parts))
paths.update(p for p in root.iterdir() if p.is_file() and p.suffix in ('.py','.json','.yaml','.md'))
for row in json.loads((eng/'asset_receipt.json').read_text())['links']:
    link=Path(row['link']);paths.update([link] if link.is_file() else [link/name for name in row['files']])
paths.update([eng/'asset_receipt.json',eng/'build_final/manifest.json',semantic/'DEPLOYED.json'])
files={str(p):sha(p) for p in sorted(paths)}
save(root/'protected_inputs.json',dict(product_revision=revision,files=files))
files[str(root/'protected_inputs.json')]=sha(root/'protected_inputs.json')
commands={}
for phase,subset in [('main',cases[:2]),('capacity',cases[2:])]:
    campaign='capacity-20261125-g2-'+phase
    wrapped=[]
    for case in subset:
        argv=['/usr/bin/python3',str(root/'case_gate.py'),'--bundle',str(root/'dispatch_bundle.json'),
              '--case',case['id'],'--evidence',case['evidence'],'--box-count',str(case['box_count'])]
        item=dict(id=case['id'],evidence=case['evidence'],argv=argv,timeout_s=case['timeout_s'])
        if not case['allow_bounded_stop']:item['required_completed_boxes']=case['box_count']
        wrapped.append(item)
    contract=root/(phase+'_contract.json')
    save(contract,dict(schema='qualification-campaign-v1',campaign_id=campaign,cases=wrapped,frozen_files=files))
    save(root/(phase+'_control.json'),dict(campaign_id=campaign,state='run'))
    commands[phase]=[run,'/usr/bin/python3',str(work/'scripts/production/qualification_campaign.py'),
        '--contract',str(contract),'--control',str(root/(phase+'_control.json')),
        '--output',str(evaluation/(phase+'_owner'))]
files=dict(files)
for name in ('main','capacity'):files[str(root/(name+'_contract.json'))]=sha(root/(name+'_contract.json'))
commands['verify']=['/usr/bin/python3',str(root/'verify_dispatch.py'),'--bundle',str(root/'dispatch_bundle.json')]
commands['live_check']=commands['verify']+['--live']
commands['install']=[run,'/usr/bin/python3',str(work/'scripts/production/check_install.py'),
                     '--output',str(evaluation/'install.json')]
commands['rehearsal']=[run,'/usr/bin/python3',str(work/'scripts/production/rehearsal.py'),
    '--evidence',str(evaluation/'rehearsal'),'--semantic-deps',str(semantic),
    '--build-receipt',str(eng/'build_final/manifest.json'),'--profile-config',str(root/'coverage1_profile.yaml'),
    '--domain','7','--occupancy-backend','observer','--observation-sources','rgbd_lidar',
    '--wall-time-s','900','--cleanup-time-s','90']
commands['capacity_report']=[run,'/usr/bin/python3',str(work/'scripts/production/capacity_report.py'),
    '--contract',str(root/'capacity_contract.json'),'--owner',str(evaluation/'capacity_owner/result.json'),
    '--output',str(evaluation/'capacity_report')]
save(root/'dispatch_bundle.json',dict(schema='current-policy-capacity-dispatch-v1',generation=2,
    workspace=str(work),cwd=str(work),run=run,product_revision=revision,
    plan_revision='a81292da4e54801e6b173a2f5529101558345f89',evaluation=str(evaluation),
    protected_files=files,asset_receipt=str(eng/'asset_receipt.json'),semantic_receipt=str(semantic/'DEPLOYED.json'),
    rehearsal_summary=str(evaluation/'rehearsal/summary.json'),
    reviews_live_release=str(root/'reviews_live_release.json'),commands=commands,cases=cases,
    resources=dict(memory_available_bytes=20*1024**3,disk_reserve_bytes=20*1024**3,
                   campaign_disk_limit_bytes=384*1024**3,resource_poll_s=60),
    limits=dict(maximum_scored_boxes=94,scored_retries=0,entry_views=4,entry_budget_s=600,
                entry_return_reserve_s=120,preparation_budget_s=300,execution_budget_s=600),
    dispatch_ready=True,live_authorized=False,
    scope='simulation current-policy prefixes; not deployment capacity or population reliability'))
print(json.dumps(dict(bundle_sha256=sha(root/'dispatch_bundle.json'),protected_files=len(files))))
