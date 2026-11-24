"""Engineering-only G12 freeze producer. Never overwrite a frozen generation."""
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent
WORKSPACE = Path('/home/adamliao/.cache/elfin-g12-e0')
PRIMARY = BASE.parents[4]
PLAN = '0ed3ff78f721b01e7a80638408de7f1acb3aa778'
PRODUCT = 'cc41a2e88b57df3c249675f1e37a5ed5c52d97d6'
SEMANTIC = Path('/home/adamliao/.cache/elfin-semantic/20261112-operation-g1')


def sha(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            result.update(block)
    return result.hexdigest()


def write(path, record):
    with path.open('x') as stream:
        stream.write(json.dumps(record, indent=2)+'\n')


def main():
    assert not (BASE/'dispatch_bundle.json').exists(), 'Freeze exists: make a new generation, never refreeze'
    assert subprocess.check_output(['git','-C',str(WORKSPACE),'rev-parse','HEAD'],text=True).strip() == PRODUCT
    build = json.loads((BASE/'build02/manifest.json').read_text())
    assert build['passed'] and build['revision'] == PRODUCT and build['concurrent_changes'] == []
    protected = {}
    for name, expected in build['source_before'].items():
        path = WORKSPACE/name
        assert sha(path) == expected, name
        committed = subprocess.check_output(['git','-C',str(WORKSPACE),'show',PRODUCT+':'+name])
        assert hashlib.sha256(committed).hexdigest() == expected, 'Uncommitted build input: '+name
        protected[str(path)] = expected
    # Include launch/runtime tooling and all installed artifacts, never user untracked tests.
    tracked = subprocess.check_output(['git','-C',str(WORKSPACE),'ls-files','scripts/production',
        'scripts/stop_sim.sh','scripts/check_frame_contracts.py'],text=True).splitlines()
    for name in tracked + ['src/vendor/COLCON_IGNORE','deployment_ws/COLCON_IGNORE']:
        path = WORKSPACE/name
        if path.is_file():
            protected[str(path)] = sha(path)
    for path in sorted((WORKSPACE/'install-production').rglob('*')):
        if path.is_file() and '__pycache__' not in path.parts and path.suffix != '.pyc':
            protected[str(path)] = sha(path)
    input_names = ['recovery_simulation.json','recovery_provenance.json','input_profile.yaml',
        'regression_inputs.json','collected_cases.json','mechanism_matrix.json',
        'run_installed_controls.py','run_regression.py','native_prior_services.py',
        'test_dispatch_controls.py','test_prior_temporal_controls.py','dispatch_gate.py',
        'qualify_dispatch_gate.py','freeze_bundle.py','source_isolation.json','input_manifest.json','test_release_failure.py','reuse.json','CONTRACT.md','PLAN.md','release01.xml','owner_tests03.xml','native_ctest02.xml']
    for name in input_names:
        path = BASE/name
        protected[str(path)] = sha(path)
    for path in [BASE/'build02/manifest.json', SEMANTIC/'DEPLOYED.json',
                 PRIMARY/'docs/agents/reviews/2026-11-24_1048_g12-experiment-plan.md']:
        protected[str(path)] = sha(path)
    run = str(WORKSPACE/'scripts/production/run.sh')
    python = '/usr/bin/python3'
    script = lambda name: str(WORKSPACE/'scripts/production'/name)
    evaluation = BASE/'claude_eval'
    coverage = evaluation/'coverage1'
    shared = ['--semantic-deps',str(SEMANTIC),'--build-receipt',str(BASE/'build02/manifest.json'),
        '--profile-config',str(BASE/'input_profile.yaml'),'--domain','7',
        '--occupancy-backend','observer','--observation-sources','rgbd_lidar']
    simulation = [run,python,script('simulation.py'),'--evidence',str(coverage),*shared,
        '--start','--box-count','1','--map-initialization','observed-only',
        '--pickup-recovery-config',str(BASE/'recovery_simulation.json'),
        '--capture-physics','--capture-suction-inputs','--driver-timeout-s','3600','--failure-hold-s','25']
    new_files = ['src/luggage_description/test/test_surface_provenance.py',
        'src/luggage_gazebo/test/test_container_observation_capture.py',
        'src/luggage_planning/test/test_observer_initial_source.py',
        str(BASE/'test_dispatch_controls.py'),str(BASE/'test_prior_temporal_controls.py'),str(BASE/'test_release_failure.py')]
    native_build = '/home/adamliao/.cache/elfin-g12-eval-native-g2'
    commands = dict(
        verify=[python,str(BASE/'dispatch_gate.py'),'--bundle',str(BASE/'dispatch_bundle.json'),'--check-only'],
        install=[run,python,script('check_install.py'),'--output',str(evaluation/'install.json')],
        regression=[run,python,str(BASE/'run_regression.py'),'--output',str(evaluation/'regression')],
        owner_controls=[run,'env','ELFIN_CONTROL_RUN_RECORD='+str(evaluation/'owner_imports.json'),
            python,str(BASE/'run_installed_controls.py'),*new_files,
            '--basetemp='+str(evaluation/'pytest_tmp'),'--junitxml='+str(evaluation/'owner_tests.xml')],
        native_configure=['cmake','-S',str(WORKSPACE/'src/uld_occ_observer'),'-B',native_build,
            '-DOBSERVER_WITH_ROS=OFF','-DBUILD_TESTING=ON','-DCMAKE_BUILD_TYPE=Release'],
        native_build=['cmake','--build',native_build,'--parallel','2'],
        native_tests=['ctest','--test-dir',native_build,'--output-on-failure',
            '--output-junit',str(evaluation/'native_ctest.xml')],
        native_owner=[run,'env','ROS_DOMAIN_ID=207',python,str(BASE/'native_prior_services.py'),str(evaluation/'native_owner')],
        release_gate_controls=[python,str(BASE/'qualify_dispatch_gate.py'),'--output',str(evaluation/'gate_controls')],
        rehearsal=[run,python,script('rehearsal.py'),'--evidence',str(evaluation/'rehearsal'),*shared,
            '--wall-time-s','600','--cleanup-time-s','90'],
        campaign=[run,python,script('qualification_campaign.py'),'--contract',str(BASE/'evaluator_contract.json'),
            '--control',str(BASE/'control.json'),'--output',str(evaluation/'owner'),
            '--result-json',str(evaluation/'owner_result.json')])
    for name in ['timing_report','failure_window','lidar_evidence']:
        commands[name]=[run,python,script(name+'.py'),'--run',str(coverage),'--output',str(evaluation/(name+'.json'))]
    expected = json.loads((BASE/'collected_cases.json').read_text())
    assert len(expected) == len(set(expected)) == 455
    native_cases = [c.attrib['name'] for c in ET.parse(BASE/'native_ctest02.xml').findall('.//testcase')]
    owner_cases = [c.attrib['classname']+'::'+c.attrib['name'] for c in ET.parse(BASE/'owner_tests03.xml').findall('.//testcase')]
    groups = [g['id'] for g in json.loads((BASE/'mechanism_matrix.json').read_text())['groups']]
    assert len(owner_cases)==len(set(owner_cases))==36
    bundle = dict(schema='g12-dispatch-bundle-v1',generation=2,product_revision=PRODUCT,plan_revision=PLAN,
        workspace=str(WORKSPACE),cwd=str(WORKSPACE),protected_files=protected,
        expected_case_ids=expected,expected_owner_case_ids=owner_cases,expected_native_case_ids=native_cases,
        mechanism_group_ids=groups,commands=commands,simulation_argv=simulation,coverage1_evidence=str(coverage),
        reviews_live_release=str(BASE/'reviews_live_release.json'),rehearsal_summary=str(evaluation/'rehearsal/summary.json'),
        semantic_receipt=str(SEMANTIC/'DEPLOYED.json'),
        dispatch_ready={'T1':'yes','T2':'yes','T3':'no','T4':'no'},
        resources=dict(minimum_free_disk_bytes=84*2**30,minimum_available_memory_bytes=20*2**30,
            single_case_disk_limit_bytes=64*2**30,campaign_disk_limit_bytes=128*2**30,
            offline_probe_disk_limit_bytes=2*2**30,extra_trace_limit_bytes_per_box=64*2**20,
            snapshot_cache_bytes=2*2**30,possible_snapshot_payload_copies=2,
            resource_basis='Experimental admission reserves, not a production latency SLA. 64GiB case plus 20GiB disk reserve; 20GiB MemAvailable gate for full stack and up to 4GiB cache payload. Measure actual process peaks/RTF/IO.'),
        limits=dict(offline_command_s=900,build_command_s=1800,offline_total_s=14400,new_explicit_rpc=512,
            new_explicit_process=128,live_case_count=1,scored_retry_count=0),
        mutable_paths=[str(evaluation),str(BASE/'control.json'),str(BASE/'reviews_live_release.json'),native_build],
        exclusions=['Untracked test_joint_operation_cycle_native.py remains in primary workspace only',
            'Historical full-model CDR test excluded, not counted as pass or skip'],
        release_rule='Independent reviews release, exact T1 IDs, 36 T2 groups pass, fresh rehearsal and resources. Evaluator may not write release or edit/rehash frozen inputs.',
        verdict_scope='Finite deterministic AND only; 1 live box is no reliability/capacity estimate. No P1 need => P1 live not_evaluated. P2/P3 real deployment not_evaluated.')
    write(BASE/'dispatch_bundle.json',bundle)
    with (BASE/'protected.sha256').open('x') as stream:
        for path, value in sorted(protected.items()):
            stream.write(value+'  '+path+'\n')
    frozen = dict(protected)
    frozen[str(BASE/'dispatch_bundle.json')]=sha(BASE/'dispatch_bundle.json')
    frozen[str(BASE/'protected.sha256')]=sha(BASE/'protected.sha256')
    contract = dict(schema='qualification-campaign-v1',campaign_id='g12-p1p3-20261124-g2',
        dispatch_ready='no: independent T3 release required',frozen_files=frozen,
        cases=[dict(id='coverage1',evidence=str(coverage),timeout_s=4200,required_completed_boxes=1,
            argv=[run,python,str(BASE/'dispatch_gate.py'),'--bundle',str(BASE/'dispatch_bundle.json'),
                  '--live','--evidence',str(coverage)])])
    write(BASE/'evaluator_contract.json',contract)
    write(BASE/'control.json',dict(campaign_id=contract['campaign_id'],state='run'))
    write(BASE/'FREEZE.json',dict(schema='g12-freeze-anchor-v1',product_revision=PRODUCT,plan_revision=PLAN,
        protected_count=len(protected),hashes={name:sha(BASE/name) for name in
        ['dispatch_bundle.json','protected.sha256','evaluator_contract.json']}))
    print(json.dumps(dict(protected_files=len(protected),product_revision=PRODUCT,T1_T2='ready',T3='gated')))


if __name__ == '__main__':
    main()
