"""Prepare g4 inputs only; never launch or modify a scored case."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tarfile

ROOT = Path.cwd()
OUT = Path(__file__).resolve().parent
OLD = ROOT/'docs/status/evidence/packing_search_coverage/20261119'
BUILD = json.loads((OUT/'build/manifest.json').read_text())
assert BUILD['passed'] and BUILD['concurrent_changes']==[]
assert json.loads((OUT/'install.json').read_text())['passed']
assert json.loads((OUT/'test_identity.json').read_text())['complete']
assert json.loads((OUT/'native_final/command.json').read_text())['exit_code']==0
PLAN = subprocess.check_output(['git','rev-parse','ae845296'],text=True).strip()
REVISION = BUILD['revision']

def rewrite(value):
    if isinstance(value,str):
        return value.replace(str(OLD),str(OUT)).replace(str(OUT/'build_final'),str(OUT/'build'))
    if isinstance(value,list):return [rewrite(x) for x in value]
    if isinstance(value,dict):return {k:rewrite(v) for k,v in value.items()}
    return value

evaluation = OUT/'evaluation'
evaluation.mkdir(exist_ok=False)
freeze = OUT/'freeze'
freeze.mkdir(exist_ok=False)
commands = rewrite(json.loads((OLD/'evaluation/commands.json').read_text()))
(evaluation/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
original = json.loads((OLD/'evaluation/evaluator_contract.json').read_text())
contract = rewrite({k:v for k,v in original.items() if k!='frozen_files'})
contract.update(campaign_id='packing-native-coverage-20261119-eval-g4',
                artifact_revision=REVISION,plan_revision=PLAN)
paths = {Path(rewrite(p)) for p in original['frozen_files']}
paths.update(ROOT/p for p in BUILD['source_after'])
paths.update(p for p in (ROOT/'install-production').rglob('*')
             if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.pyc')
paths.update((ROOT/'docs/plans/PACKING_NATIVE_COVERAGE_ACCEPTANCE_20261119.md',
              ROOT/'docs/plans/PACKING_NATIVE_COVERAGE_REPAIR_20261119.md',
              ROOT/'.agents/skills/elfin-regression-closure/SKILL.md',
              evaluation/'commands.json'))
missing = [str(p) for p in paths if not p.is_file()]
assert not missing, missing
files = {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
# The current installed/source boundary must agree with the successful build.
assert all(files[str(ROOT/p)]==h for p,h in BUILD['source_after'].items())
source = [p for p in sorted(paths) if p.is_relative_to(ROOT)
          and p.relative_to(ROOT).parts[0] in ('src','scripts','deployment_ws','.agents')]
with tarfile.open(freeze/'source.tar.gz','w:gz') as archive:
    for p in source:archive.add(p,arcname=str(p.relative_to(ROOT)),recursive=False)
(freeze/'dirty.patch').write_bytes(subprocess.check_output(['git','diff','--binary','HEAD']))
(freeze/'status.z').write_bytes(subprocess.check_output(['git','status','--porcelain=v1','-z']))
identity=dict(revision=PLAN,build_revision=REVISION,source_files=len(source),
              frozen_files=len(files),files=files,
              symlinks={str(p):os.readlink(p) for p in paths if p.is_symlink()})
(freeze/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')
contract['frozen_files']=files
(evaluation/'evaluator_contract.json').write_text(json.dumps(contract,indent=2)+'\n')
(evaluation/'control.json').write_text(json.dumps(dict(campaign_id=contract['campaign_id'],state='run'),indent=2)+'\n')
assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in files.items())
print(json.dumps(dict(artifact_revision=REVISION,plan_revision=PLAN,source_files=len(source),
                     frozen_files=len(files),drift=0,missing=0),indent=2))
