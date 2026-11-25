"""Freeze concrete dispatch inputs once, after product/build/plan are committed."""
import hashlib
import json
from pathlib import Path
import subprocess

BASE = Path(__file__).resolve().parent
PRIMARY = BASE.parents[5]
WORKSPACE = Path('/home/adamliao/.cache/elfin-entry-survey-20261125')
EVAL = BASE.parent/'claude_entry_eval'
ENGINEERING = BASE.parent/'engineering'
DEPS = Path('/home/adamliao/.cache/elfin-semantic/20261112-operation-g1')


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            value.update(chunk)
    return value.hexdigest()


def save(path, value):
    with Path(path).open('x') as stream:
        stream.write(json.dumps(value, indent=2)+'\n')


def main():
    receipt_path = ENGINEERING/'build01/manifest.json'
    receipt = json.loads(receipt_path.read_text())
    assert receipt['passed'] is True and receipt['concurrent_changes'] == []
    assert not subprocess.check_output(['git','-C',str(WORKSPACE),'status','--porcelain'],text=True).strip()
    revision = subprocess.check_output(['git','-C',str(WORKSPACE),'rev-parse','HEAD'],text=True).strip()
    assert revision == receipt['revision']
    protected = {str(WORKSPACE/name): digest for name,digest in receipt['source_after'].items()}
    for folder in (WORKSPACE/'install-production', WORKSPACE/'scripts/production'):
        for p in sorted(folder.rglob('*')):
            if p.is_file() and not {'__pycache__','.pytest_cache'} & set(p.parts) and p.suffix != '.pyc':
                protected[str(p)] = sha(p)
    for p in [*BASE.glob('*.py'), BASE/'input_profile.yaml',BASE/'recovery_simulation.json',
              BASE/'asset_receipt.json',BASE/'install_after_assets.json',BASE/'CLAUDE_EXECUTION.md',
              BASE/'BOUND_PLAN.md',BASE/'gate_controls02/controls_summary.json',receipt_path,
              DEPS/'DEPLOYED.json',ENGINEERING/'installed01/tests.xml',
              ENGINEERING/'installed01/install.json', BASE.parent/'entry_validation_plan/PLAN.md']:
        protected[str(p)] = sha(p)
    for name, digest in protected.items():
        assert sha(name) == digest, name
    run = str(WORKSPACE/'scripts/production/run.sh')
    script = lambda n:str(WORKSPACE/'scripts/production'/n)
    common = ['--semantic-deps',str(DEPS),'--build-receipt',str(receipt_path),
              '--profile-config',str(BASE/'input_profile.yaml'),'--domain','7',
              '--occupancy-backend','observer','--observation-sources','rgbd_lidar']
    bundle_path = BASE/'dispatch_bundle.json'
    verify = ['/usr/bin/python3',str(BASE/'verify_dispatch.py'),'--bundle',str(bundle_path)]
    bundle = dict(schema='uld-entry-survey-dispatch-v1',generation=1,workspace=str(WORKSPACE),
        cwd=str(WORKSPACE),product_revision=revision,
        plan_revision=subprocess.check_output(['git','-C',str(PRIMARY),'rev-parse','HEAD'],text=True).strip(),
        evaluation=str(EVAL),protected_files=protected,asset_receipt=str(BASE/'asset_receipt.json'),
        semantic_receipt=str(DEPS/'DEPLOYED.json'),rehearsal_summary=str(EVAL/'rehearsal/summary.json'),
        reviews_live_release=str(BASE/'reviews_live_release.json'),
        resources=dict(minimum_free_disk_bytes=84*2**30,minimum_available_memory_bytes=20*2**30,
                       single_case_disk_limit_bytes=64*2**30,total_disk_limit_bytes=128*2**30),
        limits=dict(survey_cases=1,product_boxes=0,survey_retry_count=0,survey_budget_s=600,
                    survey_new_views_budget_s=480,return_reserve_s=120,max_views=4,
                    driver_timeout_s=1200,rehearsal_wall_s=900,cleanup_s=90),
        commands=dict(verify=verify,live_check=verify+['--live'],
            install=[run,'/usr/bin/python3',script('check_install.py'),'--output',str(EVAL/'install.json')],
            rehearsal=[run,'/usr/bin/python3',script('rehearsal.py'),'--evidence',str(EVAL/'rehearsal'),
                       *common,'--wall-time-s','900','--cleanup-time-s','90'],
            survey=[run,'/usr/bin/python3',script('simulation.py'),'--evidence',str(EVAL/'survey01'),
                *common,'--pickup-recovery-config',str(BASE/'recovery_simulation.json'),
                '--map-initialization','observed-only','--entry-survey-config',
                str(WORKSPACE/'scripts/production/config/entry_survey_v1.json'),
                '--start','--entry-survey-only','--driver-timeout-s','1200','--failure-hold-s','25']),
        dispatch_ready='preflight and rehearsal ready; survey requires independent release',
        exclusions=['No source/config/test/build/freeze/release edits by evaluator',
                    'No product cases, carry calls, P2 record fabrication or automatic follow-up'],
        profile_override='Exact existing profile; explicit rgbd_lidar override supersedes its historical rgbd setting.')
    save(bundle_path,bundle)
    (BASE/'protected.sha256').write_text(''.join(v+'  '+k+'\n' for k,v in sorted(protected.items())))
    save(BASE/'FREEZE.json',dict(schema='uld-entry-survey-freeze-v1',product_revision=revision,
        plan_revision=bundle['plan_revision'],protected_count=len(protected),
        bundle_sha256=sha(bundle_path),protected_list_sha256=sha(BASE/'protected.sha256')))
    print(json.dumps(dict(passed=True,protected_count=len(protected),bundle_sha256=sha(bundle_path))))


if __name__ == '__main__':
    main()
