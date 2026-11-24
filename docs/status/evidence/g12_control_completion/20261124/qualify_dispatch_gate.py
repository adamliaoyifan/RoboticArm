"""Real CLI controls for the release gate; synthetic files, never launch live."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

parser = argparse.ArgumentParser()
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=False)
folder = args.output.resolve()
def save(name, value):
    path = folder/name
    path.write_text(json.dumps(value, indent=2)+'\n')
    return path
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
source = save('protected.json', {'identity': 'synthetic'})
groups = ['control-'+str(i) for i in range(36)]
t1 = save('T1.json', dict(passed=True, expected_case_ids=['synthetic-case']))
t2 = save('T2.json', dict(passed=True, groups=[dict(id=g, verdict='pass') for g in groups]))
rehearsal = save('rehearsal.json', dict(outcome='STARTUP_READY'))
release = folder/'release.json'
bundle = save('bundle.json', dict(protected_files={str(source): sha(source)}, workspace=str(Path.cwd()),
    product_revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
    reviews_live_release=str(release), expected_case_ids=['synthetic-case'], mechanism_group_ids=groups,
    rehearsal_summary=str(rehearsal), resources=dict(minimum_free_disk_bytes=0, minimum_available_memory_bytes=0)))
def authorize():
    save('release.json', dict(authority_role='reviews', live_authorized=True, bundle_sha256=sha(bundle),
        reports={s:dict(path=str(p), sha256=sha(p)) for s,p in [('T1',t1),('T2',t2)]}))
rows = []
def check(name, flags, status, reason=None):
    command = [sys.executable, str(Path(__file__).with_name('dispatch_gate.py')), '--bundle', str(bundle), *flags]
    result = subprocess.run(command, capture_output=True, text=True, timeout=20)
    save(name+'.json', dict(command=command, exit_code=result.returncode, stdout=result.stdout, stderr=result.stderr))
    value = json.loads(result.stdout)
    assert result.returncode == status, (name, result.stdout, result.stderr)
    assert value['passed'] is (status == 0), value
    if reason:
        assert value['reason'].startswith(reason), value
    rows.append(dict(id=name, passed=True))
check('healthy_offline', ['--check-only'], 0)
check('missing_release', ['--live','--check-only'], 2, 'INDEPENDENT_LIVE_RELEASE_MISSING')
authorize()
check('healthy_release_check_only', ['--live','--check-only'], 0)
save('protected.json', {'identity': 'changed'})
check('input_drift', ['--check-only'], 2, 'PROTECTED_INPUT_DRIFT')
save('protected.json', {'identity': 'synthetic'})
save('T2.json', dict(passed=True, groups=[]));authorize()
check('incomplete_mechanism', ['--live','--check-only'], 2, 'T2_GROUPS_INCOMPLETE')
save('T2.json', dict(passed=False, groups=[]));authorize()
check('failed_mechanism', ['--live','--check-only'], 2, 'T2_NOT_PASSED')
save('summary.json', dict(passed=True, controls=rows, synthetic=True, live_launched=False))
print(json.dumps(dict(passed=True, controls=len(rows), live_launched=False)))
