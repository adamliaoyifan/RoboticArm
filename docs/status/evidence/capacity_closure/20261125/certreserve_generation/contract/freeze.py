"""Freeze the repaired product; preserve Q7 and disclose the single human-authorized owner."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import yaml

root=Path(__file__).resolve().parent
base=root.parent
prior=base.parent
work=Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126')
eng=base/'engineering'
evaluation=base/'evaluation'
old_path=prior/'dispatch_review_g3/dispatch_bundle.json'
old=json.loads(old_path.read_text())
run=str(work/'scripts/production/run.sh')
revision=subprocess.check_output(['git','-C',str(work),'rev-parse','HEAD'],text=True).strip()
plan_revision=subprocess.check_output(['git','-C',str(root),'rev-parse','HEAD'],text=True).strip()

def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()

def save(path,value):
    with path.open('x') as stream:stream.write(json.dumps(value,indent=2)+'\n')

if (root/'dispatch_bundle.json').exists():raise FileExistsError('Already frozen')
assert not subprocess.check_output(['git','-C',str(work),'status','--porcelain'],text=True).strip()
evaluation.mkdir(exist_ok=False)
build=json.loads((eng/'build01/manifest.json').read_text())
assert build['passed'] and not build['concurrent_changes'] and build['revision']==revision
cases=copy.deepcopy(old['cases'])
paths={work/name for name in build['source_after']}
for directory in (work/'install-production',work/'scripts/production'):
    paths.update(p for p in directory.rglob('*') if p.is_file() and p.suffix not in ('.pyc','.pyo')
                 and not {'__pycache__','.pytest_cache'}&set(p.parts))
for case in cases:
    case['evidence']=str(evaluation/case['id'])
    case['argv']=[a.replace(old['workspace'],str(work)).replace(old['evaluation'],str(evaluation))
                  .replace(str(prior/'engineering/g2/build_final/manifest.json'),str(eng/'build01/manifest.json'))
                  for a in case['argv']]
    case['argv'] = ['/usr/bin/env', 'ELFIN_OBSERVER_FLOOR_EVIDENCE='+str(evaluation/(case['id']+'_floor_provenance'))]+case['argv']
    for option in ('--profile-config','--entry-survey-config','--pickup-recovery-config'):
        path=Path(case['argv'][case['argv'].index(option)+1]);paths.add(path)
        if option=='--profile-config':
            catalog=yaml.safe_load(path.read_text()).get('spawner',{}).get('box_catalog_config')
            if catalog:paths.add(Path(catalog))
for row in json.loads((eng/'asset_receipt.json').read_text())['links']:
    link=Path(row['link']);paths.update([link] if link.is_file() else [link/name for name in row['files']])
paths.update(p for p in root.iterdir() if p.is_file() and p.suffix in ('.py','.md'))
paths.update(eng.glob('*.py'))
paths.update([old_path,eng/'asset_receipt.json',eng/'build01/manifest.json',Path(old['semantic_receipt'])])
files={str(p):sha(p) for p in sorted(paths)}
save(root/'protected_inputs.json',dict(product_revision=revision,files=files))
files[str(root/'protected_inputs.json')]=sha(root/'protected_inputs.json')
commands={}
for phase,subset in [('main',cases[:2]),('capacity',cases[2:])]:
    campaign='capacity-certreserve-g10-'+phase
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
        '--contract',str(contract),'--control',str(root/(phase+'_control.json')),'--output',str(evaluation/(phase+'_owner'))]
files=dict(files)
for name in ('main','capacity'):files[str(root/(name+'_contract.json'))]=sha(root/(name+'_contract.json'))
commands['verify']=['/usr/bin/python3',str(root/'verify_dispatch.py'),'--bundle',str(root/'dispatch_bundle.json')]
commands['live_check']=commands['verify']+['--live']
commands['rehearsal']=[a.replace(old['workspace'],str(work))
    .replace(str(prior/'engineering/g2/build_final/manifest.json'),str(eng/'build01/manifest.json'))
    .replace(str(prior/'claude_eval_g2/rehearsal'),str(evaluation/'rehearsal')) for a in old['commands']['rehearsal']]
commands['install']=[run,'/usr/bin/python3',str(work/'scripts/production/check_install.py'),'--output',str(evaluation/'install.json')]
commands['capacity_report']=[run,'/usr/bin/python3',str(work/'scripts/production/capacity_report.py'),
    '--contract',str(root/'capacity_contract.json'),'--owner',str(evaluation/'capacity_owner/result.json'),
    '--output',str(evaluation/'capacity_report')]
save(root/'dispatch_bundle.json',dict(schema=old['schema'],generation=10,
    workspace=str(work),cwd=str(work),run=run,product_revision=revision,plan_revision=plan_revision,
    evaluation=str(evaluation),protected_files=files,asset_receipt=str(eng/'asset_receipt.json'),
    semantic_receipt=old['semantic_receipt'],rehearsal_summary=str(evaluation/'rehearsal/summary.json'),
    reviews_live_release=str(root/'reviews_live_release.json'),commands=commands,cases=cases,
    review_authority=dict(reviewer_agent='codex',reviewer_is_implementer=True,evaluator_agent='codex',
                          user_decision=str(root/'ROLE_DECISION.md')),
    resources=old['resources'],limits=old['limits'],dispatch_ready=True,live_authorized=False,
    previous_generation=dict(bundle=str(prior/'precision_generation/contract/dispatch_bundle.json'),
        sha256=sha(prior/'precision_generation/contract/dispatch_bundle.json'),attempted_boxes=4,
        coverage1='PASS',original3='FAIL_2_OF_3_SEARCH_INCOMPLETE_TIMING_COMPLETE',capacity='not_evaluated',
        earlier_bundle=str(old_path),earlier_attempted_boxes=2),
    scope='simulation current-policy prefixes; not deployment capacity or population reliability'))
print(json.dumps(dict(bundle_sha256=sha(root/'dispatch_bundle.json'),protected_files=len(files))))
