"""Freeze the new installed artifact; preserve prior judgments and workloads."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import yaml
from verify_dispatch import verify_engineering_gate

ROOT = Path(__file__).resolve().parent
BASE = ROOT.parent
ENG = BASE/'engineering'
WORK = Path('/tmp/elfin-capacity-geometry-20261127')
PRIOR = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/compact_capacity_exploration/20261126')
OLD_PATH = PRIOR/'contract_g7/dispatch_bundle.json'
OLD = json.loads(OLD_PATH.read_text())
EVALUATION = BASE/'evaluation'
PLAN = '44596440bf00bef58232c8f0c57556c11317a378'


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            digest.update(block)
    return digest.hexdigest()


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2)
        stream.write('\n')


def adapt(value):
    return (value.replace(OLD['workspace'], str(WORK))
        .replace(str(PRIOR/'engineering/build07/manifest.json'), str(ENG/'build02/manifest.json'))
        .replace(OLD['evaluation'], str(EVALUATION))
        .replace(str(PRIOR/'contract_g7'), str(ROOT)))


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--gate', type=Path, required=True,
                    help='Passing engineering audit to bind; prior attempts stay unchanged.')
args = parser.parse_args()
assert not (ROOT/'dispatch_bundle.json').exists()
assert not subprocess.check_output(['git','-C',str(WORK),'status','--porcelain'],text=True).strip()
revision = subprocess.check_output(['git','-C',str(WORK),'rev-parse','HEAD'],text=True).strip()
build = json.loads((ENG/'build02/manifest.json').read_text())
assert build['passed'] and not build['concurrent_changes'] and build['revision'] == revision
assert json.loads((ENG/'install02.json').read_text())['passed']
gate_path = args.gate.resolve()
gate = verify_engineering_gate(gate_path, workspace=str(WORK), product_revision=revision)
EVALUATION.mkdir(exist_ok=False)
run = str(WORK/'scripts/production/run.sh')
cases = copy.deepcopy(OLD['cases'])
for case in cases:
    case['evidence'] = str(EVALUATION/case['id'])
    case['argv'] = [adapt(value) for value in case['argv']]
paths = {WORK/name for name in build['source_after']}
for directory in (WORK/'install-production', WORK/'scripts/production'):
    paths.update(path for path in directory.rglob('*') if path.is_file()
        and path.suffix not in ('.pyc','.pyo') and not {'__pycache__','.pytest_cache'} & set(path.parts))
for case in cases:
    for option in ('--profile-config','--entry-survey-config','--pickup-recovery-config'):
        path = Path(case['argv'][case['argv'].index(option)+1]); paths.add(path)
        if option == '--profile-config':
            paths.add(Path(yaml.safe_load(path.read_text())['spawner']['box_catalog_config']))
for row in json.loads((ENG/'asset_receipt.json').read_text())['links']:
    link = Path(row['link'])
    paths.update([link] if link.is_file() else [link/name for name in row['files']])
paths.update(path for path in ROOT.rglob('*') if path.is_file()
    and path.suffix in ('.yaml','.py','.md','.json'))
paths.update(ENG.glob('*.py'))
# The offline campaign reporter reuses these pure, frozen G7 geometry helpers.
paths.update(PRIOR/'comparison'/name for name in ('layout_report.py', 'layout_metrics.py'))
paths.update([ENG/'asset_receipt.json',ENG/'build02/manifest.json',OLD_PATH,Path(OLD['semantic_receipt'])])
paths.add(gate_path)
paths.update(Path(name) for name in gate['inputs'])
files = {str(path):sha(path) for path in sorted(paths)}
verify_engineering_gate(gate_path, workspace=str(WORK), product_revision=revision, protected_files=files)
save(ROOT/'protected_inputs.json',dict(product_revision=revision,files=files))
files[str(ROOT/'protected_inputs.json')] = sha(ROOT/'protected_inputs.json')
commands = {}
for phase, subset in [('main',cases[:2]),('capacity',cases[2:])]:
    campaign = 'capacity-geometry-20261127-g1-'+phase
    wrapped = []
    for case in subset:
        argv = ['/usr/bin/python3',str(ROOT/'case_gate.py'),'--bundle',str(ROOT/'dispatch_bundle.json'),
                '--case',case['id'],'--evidence',case['evidence'],'--box-count',str(case['box_count'])]
        item = dict(id=case['id'],evidence=case['evidence'],argv=argv,timeout_s=case['timeout_s'])
        if not case['allow_bounded_stop']:
            item['required_completed_boxes'] = case['box_count']
        wrapped.append(item)
    contract = ROOT/(phase+'_contract.json')
    save(contract,dict(schema='qualification-campaign-v1',campaign_id=campaign,cases=wrapped,frozen_files=files))
    save(ROOT/(phase+'_control.json'),dict(campaign_id=campaign,state='run'))
    commands[phase] = [run,'/usr/bin/python3',str(WORK/'scripts/production/qualification_campaign.py'),
        '--contract',str(contract),'--control',str(ROOT/(phase+'_control.json')),
        '--output',str(EVALUATION/(phase+'_owner'))]
for name in ('main','capacity'):
    files[str(ROOT/(name+'_contract.json'))] = sha(ROOT/(name+'_contract.json'))
commands['verify'] = ['/usr/bin/python3',str(ROOT/'verify_dispatch.py'),'--bundle',str(ROOT/'dispatch_bundle.json')]
commands['live_check'] = commands['verify']+['--live']
commands['rehearsal'] = [adapt(value) for value in OLD['commands']['rehearsal']]
commands['install'] = [run,'/usr/bin/python3',str(WORK/'scripts/production/check_install.py'),
    '--output',str(EVALUATION/'install.json')]
commands['capacity_report'] = [run,'/usr/bin/python3',str(WORK/'scripts/production/capacity_report.py'),
    '--contract',str(ROOT/'capacity_contract.json'),'--owner',str(EVALUATION/'capacity_owner/result.json'),
    '--output',str(EVALUATION/'capacity_report')]
save(ROOT/'dispatch_bundle.json',dict(schema=OLD['schema'],generation=1,workspace=str(WORK),cwd=str(WORK),
    run=run,product_revision=revision,plan_revision=PLAN,evaluation=str(EVALUATION),protected_files=files,
    engineering_gate=str(gate_path),
    asset_receipt=str(ENG/'asset_receipt.json'),semantic_receipt=OLD['semantic_receipt'],
    rehearsal_summary=str(EVALUATION/'rehearsal/summary.json'),reviews_live_release=str(ROOT/'reviews_live_release.json'),
    commands=commands,cases=cases,review_authority=dict(reviewer_agent='codex',reviewer_is_implementer=True,
        evaluator_agent='codex',user_decision=str(ROOT/'ROLE_DECISION.md')),
    resources=OLD['resources'],limits=OLD['limits'],dispatch_ready=True,live_authorized=False,
    baseline=dict(bundle=str(OLD_PATH),sha256=sha(OLD_PATH),completed_boxes=dict(coverage1=1,original3=3,seed0=3,seed1=0,seed2=3)),
    capacity_targets=dict(coverage1=1,original3=3,seed0=4,seed1=1,seed2=4),
    target_rule='Each finite case separately; continue seeds to stop/64, no reliability estimate or stitched prefix.',
    spatial_geometry_update='not_evaluated; temporal evidence only; retained bound unchanged',
    scope='simulation compact placement finite-prefix evaluation; no hardware/population/physical upper capacity claim'))
print(json.dumps(dict(bundle_sha256=sha(ROOT/'dispatch_bundle.json'),protected_files=len(files),product_revision=revision)))
