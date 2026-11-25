"""Freeze new offline judge and unstarted seeds; keep product/run identities."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parent
base = root.parent
previous = base.parent
old_path = previous/'contract/dispatch_bundle.json'
old = json.loads(old_path.read_text())


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2)
        stream.write('\n')


assert not (root/'dispatch_bundle.json').exists()
files = copy.deepcopy(old['protected_files'])
for path, digest in files.items():
    assert sha(path) == digest, path
for directory in (root, base/'judge', base/'engineering'):
    for path in directory.rglob('*'):
        if path.is_file() and path.suffix in ('.py', '.md'):
            files[str(path)] = sha(path)
files[str(old_path)] = sha(old_path)
owner_path = previous/'evaluation/capacity_owner/result.json'
owner = json.loads(owner_path.read_text())
assert owner['cases'][0]['completed_boxes'] == 3
assert owner['cases'][1]['id'] == 'seed1' and owner['cases'][1]['exit_code'] == 2
files[str(owner_path)] = sha(owner_path)
cases = copy.deepcopy(old['cases'])
for case in cases[3:]:
    assert not Path(case['evidence']).exists(), 'Do not retry entered cases'
campaign = 'capacity-certreserve-g10-audit-continuation'
wrapped = []
for case in cases[3:]:
    argv = ['/usr/bin/python3', str(root/'case_gate.py'), '--bundle', str(root/'dispatch_bundle.json'),
            '--case', case['id'], '--evidence', case['evidence'], '--box-count', str(case['box_count'])]
    wrapped.append(dict(id=case['id'], evidence=case['evidence'], argv=argv, timeout_s=case['timeout_s']))
contract = root/'capacity_contract.json'
save(contract, dict(schema='qualification-campaign-v1', campaign_id=campaign, cases=wrapped,
                    frozen_files=files))
save(root/'capacity_control.json', dict(campaign_id=campaign, state='run'))
files[str(contract)] = sha(contract)
bundle = copy.deepcopy(old)
bundle.update(generation=11, plan_revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
    protected_files=files, timing_judge=str(base/'judge/timing_report.py'),
    audit_root=str(base/'evaluation/audits'),
    rehearsal_summary=str(base/'evaluation/rehearsal/summary.json'),
    reviews_live_release=str(root/'reviews_live_release.json'),
    review_authority=dict(reviewer_agent='codex',reviewer_is_implementer=True,evaluator_agent='codex',
                          user_decision=str(root/'ROLE_DECISION.md')),
    previous_generation=dict(bundle=str(old_path),sha256=sha(old_path),owner=str(owner_path),
                             owner_sha256=sha(owner_path),seed0='completed3_search_incomplete',
                             seed1='preflight_only_no_simulator',seed2='unentered'))
run = old['run']
workspace = Path(old['workspace'])
bundle['commands'] = dict(
    verify=['/usr/bin/python3',str(root/'verify_dispatch.py'),'--bundle',str(root/'dispatch_bundle.json')],
    capacity=[run,'/usr/bin/python3',str(workspace/'scripts/production/qualification_campaign.py'),
              '--contract',str(contract),'--control',str(root/'capacity_control.json'),
              '--output',str(base/'evaluation/capacity_owner')],
    capacity_report=[run,'/usr/bin/python3',str(base/'judge/capacity_report.py'),
                     '--contract',str(contract),'--owner',str(base/'evaluation/capacity_owner/result.json'),
                     '--output',str(base/'evaluation/capacity_report')],
    rehearsal=[a.replace(str(previous/'evaluation/rehearsal'),str(base/'evaluation/rehearsal'))
               for a in old['commands']['rehearsal']])
bundle['commands']['live_check']=bundle['commands']['verify']+['--live']
save(root/'dispatch_bundle.json', bundle)
print(json.dumps(dict(bundle_sha256=sha(root/'dispatch_bundle.json'),protected=len(files),
                      product_revision=bundle['product_revision'],unstarted_cases=['seed1','seed2'])))
