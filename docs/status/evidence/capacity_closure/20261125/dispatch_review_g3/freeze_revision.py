"""Freeze a prospective dispatch-role amendment without editing the old freeze."""
import copy
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
BASE = ROOT.parent


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2)
        stream.write('\n')


if (ROOT/'dispatch_bundle.json').exists():
    raise FileExistsError('revision already frozen')
old_path = BASE/'dispatch/dispatch_bundle.json'
old = json.loads(old_path.read_text())
assert not (BASE/'claude_eval_g2/main_owner').exists(), 'cannot supersede after scoring started'
assert not (BASE/'claude_eval_g2/capacity_owner').exists()
bundle = copy.deepcopy(old)
new_evaluation = str(BASE/'claude_eval_g3')
bundle.update(generation=3, evaluation=new_evaluation,
    supersedes_bundle=dict(path=str(old_path), sha256=sha(old_path)),
    review_authority=dict(reviewer_agent='codex', reviewer_is_implementer=True,
                          user_decision=str(ROOT/'ROLE_DECISION.md')),
    reviews_live_release=str(ROOT/'reviews_live_release.json'))
protected = dict(old['protected_files'])
protected[str(old_path)] = sha(old_path)
for path in list(ROOT.glob('*.py'))+list(ROOT.glob('*.md')):
    protected[str(path)] = sha(path)
for path in (BASE/'review_role_alignment').rglob('*'):
    if path.is_file() and not {'__pycache__', '.pytest_cache', '.git'} & set(path.parts):
        protected[str(path)] = sha(path)
for case in bundle['cases']:
    case['evidence'] = case['evidence'].replace(old['evaluation'], new_evaluation)
    case['argv'] = [a.replace(old['evaluation'], new_evaluation) for a in case['argv']]
commands = copy.deepcopy(old['commands'])
for phase in ('main', 'capacity'):
    old_contract = json.loads((BASE/'dispatch'/(phase+'_contract.json')).read_text())
    old_contract['campaign_id'] = old_contract['campaign_id'].replace('-g2-', '-g3-')
    old_contract['frozen_files'] = dict(protected)
    for case in old_contract['cases']:
        case['evidence'] = case['evidence'].replace(old['evaluation'], new_evaluation)
        case['argv'] = [a.replace(str(BASE/'dispatch'), str(ROOT))
                       .replace(old['evaluation'], new_evaluation) for a in case['argv']]
    target = ROOT/(phase+'_contract.json')
    save(target, old_contract)
    save(ROOT/(phase+'_control.json'), dict(campaign_id=old_contract['campaign_id'], state='run'))
    protected[str(target)] = sha(target)
    commands[phase] = [a.replace(str(BASE/'dispatch'), str(ROOT))
                      .replace(old['evaluation'], new_evaluation) for a in commands[phase]]
for name in ('verify', 'live_check', 'capacity_report'):
    commands[name] = [a.replace(str(BASE/'dispatch'), str(ROOT))
                     .replace(old['evaluation'], new_evaluation) for a in commands[name]]
commands['install'] = [a.replace(old['evaluation'], new_evaluation) for a in commands['install']]
# The already-completed rehearsal retains its exact argv and original identity.
# It is reused, never executed a second time under the old output path.
bundle.update(commands=commands, protected_files=protected, rehearsal_reused=True)
save(ROOT/'dispatch_bundle.json', bundle)
print(json.dumps(dict(bundle_sha256=sha(ROOT/'dispatch_bundle.json'),
                      protected_files=len(protected), product_revision=bundle['product_revision'])))
