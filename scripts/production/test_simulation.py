"""Behavioural checks for installed-driver selection and reference capture."""
import gzip
import importlib.util
from pathlib import Path
import threading
import pytest
from pickup_continuation_fixtures import case_archive


def module(name):
    spec=importlib.util.spec_from_file_location(name,Path(__file__).with_name(name+'.py'))
    result=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def test_staged_profile_survives_relocation_and_parent_changes(tmp_path):
    from luggage_description.operation_defaults import resolve_operation
    from luggage_description.runtime_profile import load_profile

    settings = tmp_path / 'settings'
    settings.mkdir()
    (settings / 'base.yaml').write_text('runtime: {gui: false, operation_candidate_limit: 8}\n')
    child = settings / 'child.yaml'
    child.write_text('extends: base.yaml\noperation_candidate_limit: 11\n')
    leaf = tmp_path / 'leaf.yaml'
    leaf.write_text('extends: settings/child.yaml\noperation_post_place_views: 0\n')
    expected = load_profile(leaf)
    original = resolve_operation('/share', expected, {'gui': True})
    evidence = tmp_path / 'evidence'
    evidence.mkdir()
    staged = module('simulation').freeze_launch_profile(leaf, evidence)
    leaf.write_text('operation_post_place_views: 3\n')
    child.write_text('operation_candidate_limit: 32\n')
    settings.rename(tmp_path / 'moved')
    staged = staged.rename(tmp_path / 'relocated.yaml')
    frozen = load_profile(staged)
    assert frozen == expected
    assert frozen.sources == expected.sources
    assert 'extends:' not in staged.read_text()
    config = resolve_operation('/share', frozen, {'gui': True})
    assert config.digest == original.digest
    assert config['operation_candidate_limit'] == '11'
    assert config['operation_post_place_views'] == '0'
    assert config['gui'] == 'true'


def test_staged_package_profile_preserves_operation_digest(tmp_path, monkeypatch):
    from luggage_description.operation_defaults import ARM_OPERATION_PROFILE, resolve_operation
    from luggage_description.runtime_profile import load_profile

    source = Path(__file__).with_name('config') / 'observed_cpp_vertical.yaml'
    original = resolve_operation('/share', load_profile(source), {})
    assert original.sources['operation_search_mode'] == ARM_OPERATION_PROFILE
    staged = module('simulation').freeze_launch_profile(source, tmp_path)
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))
    frozen = resolve_operation('/share', load_profile(staged), {})
    assert dict(frozen) == dict(original)
    assert frozen.sources == original.sources
    assert frozen.digest == original.digest


def test_staged_checkout_base_keeps_hardware_identity(tmp_path):
    from luggage_description.hardware_operation import resolve_hardware_arm
    from luggage_description.runtime_profile import load_profile

    base = Path(__file__).resolve().parents[2] / 'src/luggage_description/config/arm_operation_shared.yaml'
    site = tmp_path / 'site.yaml'
    site.write_text(f'extends: {base}\noperation_candidate_limit: 11\n')
    original = resolve_hardware_arm('/share', load_profile(site), {})
    staged = module('simulation').freeze_launch_profile(site, tmp_path)
    frozen = resolve_hardware_arm('/share', load_profile(staged), {})
    assert frozen['operation_search_mode'] == 'legacy'
    assert frozen.digest == original.digest


def test_readiness_never_forwards_motion_or_cycle_flags():
    runner=module('simulation')
    command=runner.client_command('/run','/evidence',three_box=True,prepick_replans=2)
    assert command[:4]==['ros2','run','luggage_sim_runtime','joint_operation_sim_driver.py']
    assert '--start' not in command and '--three-box' not in command
    assert '--prepick-replans' not in command
    assert runner.client_timeout_s(start=False,three_box=True)==180.


def test_declared_size_fixture_reaches_only_a_started_driver_and_relabels_the_outcome():
    runner=module('simulation')
    command=runner.client_command('/run','/evidence',start=True,box_count=5,eval_declared_size=True)
    assert '--start' in command and command[command.index('--box-count')+1]=='5'
    assert command.count('--eval-declared-size')==1
    # The readiness pass of the same run neither carries nor needs the fixture.
    readiness=runner.client_command('/run','/evidence',box_count=5,eval_declared_size=True)
    assert '--eval-declared-size' not in readiness and '--start' not in readiness
    assert '--eval-declared-size' not in runner.client_command('/run','/evidence',box_count=5)
    # The fixture itself lives in perception: only an explicit run turns it on there.
    launch=runner.simulation_launch_command('/profile.yaml','/run','/deps','observer','rgbd',eval_declared_size=True)
    assert launch[launch.index('eval_declared_size:=true')]=='eval_declared_size:=true'
    assert not any(item.startswith('eval_declared_size') for item in
                   runner.simulation_launch_command('/profile.yaml','/run','/deps','observer','rgbd'))
    manifest=dict(residuals_after=[],capture_complete=True)
    measured=runner.final_result(manifest,0,start=True,three_box=False,box_count=5)
    declared=runner.final_result(manifest,0,start=True,three_box=False,box_count=5,declared_size=True)
    assert measured==('BOX_LIMIT_REACHED',0)
    assert declared==('BOX_LIMIT_REACHED_DECLARED_SIZE',0)
    assert runner.final_result(manifest,1,start=True,three_box=False,box_count=5,declared_size=True)==('INCOMPLETE',1)
    assert runner.final_result(manifest,0,start=False,three_box=False,declared_size=True)==('STARTUP_READY',0)


def test_detector_diagnosis_topics_are_recorded_only_on_request():
    runner=module('simulation')
    plain=runner.sensor_capture_topics(observation_sources='rgbd')
    diagnosed=runner.sensor_capture_topics(observation_sources='rgbd',detector_diagnosis=True)
    assert set(runner.DETECTOR_DIAGNOSIS_TOPICS)<=set(diagnosed)
    assert not set(runner.DETECTOR_DIAGNOSIS_TOPICS)&set(plain)
    with_inputs=runner.sensor_capture_topics(observation_sources='rgbd',detector_inputs=True)
    both=runner.sensor_capture_topics(observation_sources='rgbd',detector_inputs=True,detector_diagnosis=True)
    assert len(both)==len(set(both)) and set(both)==set(with_inputs)|set(diagnosed)


def test_newton_surface_survey_requires_packaged_preset(tmp_path):
    runner = module('simulation')
    source = Path(__file__).with_name('config') / 'entry_survey_surface.json'
    assert runner.newton_entry_survey_allowed(source)
    frozen, _ = runner.freeze_entry_survey_config(source, tmp_path)
    assert frozen.read_bytes() == source.read_bytes()
    assert not runner.newton_entry_survey_allowed(frozen.rename(tmp_path / source.name))


def test_entry_survey_is_frozen_forwarded_and_budgeted_once(tmp_path):
    import json
    import hashlib
    from dataclasses import asdict
    from luggage_sim_runtime.entry_survey import EntrySurveySettings
    runner=module('simulation')
    source=tmp_path/'source.json'
    source.write_text(json.dumps(asdict(EntrySurveySettings())))
    target, receipt=runner.freeze_entry_survey_config(source,tmp_path)
    assert target.read_bytes()==source.read_bytes()
    assert receipt['sha256']==hashlib.sha256(source.read_bytes()).hexdigest()
    command=runner.client_command('/run','/evidence',start=True,map_initialization='observed-only',
                                  entry_survey_config=target,entry_survey_only=True)
    assert command[command.index('--entry-survey-config')+1]==str(target)
    assert '--entry-survey-only' in command
    assert runner.client_timeout_s(start=True,box_count=3,entry_survey_receipt=receipt)==3300.
    assert runner.client_timeout_s(start=False,entry_survey_receipt=receipt)==180.
    assert runner.client_timeout_s(start=True,driver_timeout_s=700,entry_survey_receipt=receipt)==700
    manifest=dict(capture_complete=True,residuals_after=[])
    assert runner.final_result(manifest,0,start=True,three_box=False,entry_survey_only=True)==('ENTRY_SURVEY_COMPLETE',0)
    assert runner.final_result(manifest,1,start=True,three_box=False,entry_survey_only=True)==('INCOMPLETE',1)
    with pytest.raises(ValueError,match='OBSERVED_OR_VERIFIED'):
        runner.client_command('/run','/evidence',start=True,entry_survey_config=target)


def test_three_box_reaches_actual_driver_with_capture_and_full_budget():
    runner=module('simulation')
    command=runner.client_command('/run','/evidence',start=True,three_box=True,
        failure_hold_s=25.,prepick_replans=1,view_poses='/view.json')
    assert '--start' in command and '--three-box' in command
    assert command[command.index('--failure-hold-s')+1]=='25.0'
    assert command[command.index('--prepick-replans')+1]=='1'
    assert command[command.index('--view-poses')+1]=='/view.json'
    assert runner.client_timeout_s(start=True,three_box=True,prepick_replans=1)==4650.


def test_contacts_keep_original_acquisition_and_phase_examples(tmp_path):
    capture=module('physics_reference')
    ledger=capture.ContactLedger(tmp_path)
    raw=b'header { stamp { sec: 7 nsec: 12 } }\ncollision1 { name: "box::body" }\ncollision2 { name: "uld::floor" }'
    ledger.add(raw[:40],'carry')
    assert ledger.messages==0
    ledger.add(raw[40:]+b'\n\n','carry')
    ledger.add(raw+b'\n\n','released')
    rows=ledger.summary()['pairs']
    assert len(rows)==2 and rows[0]['first_stamp_ns']==7000000012
    assert rows[0]['phase']=='carry' and rows[1]['phase']=='released'
    assert gzip.decompress((tmp_path/rows[0]['example']).read_bytes())==raw


def test_actual_runtime_stage_is_used_for_reference_join(tmp_path):
    capture=module('physics_reference')
    directory=tmp_path/'execution'/'operation-1'
    directory.mkdir(parents=True)
    (directory/'leg_stage.json.gz').write_bytes(gzip.compress(b'{"next_leg_index": 4}'))
    (directory/'manifest.json').write_text(
        '{"phase":"EXECUTING","records":[{"file":"leg_stage.json.gz"}]}')
    assert capture.current_phase(tmp_path)=='operation-1:EXECUTING:4'


def test_capture_exception_after_successful_client_is_not_success():
    runner=module('simulation')
    manifest=dict(capture_complete=True,residuals_after=[],exception='snapshot RPC timeout')
    assert runner.final_result(manifest,0,start=True,three_box=True)==('INCOMPLETE',1)
    manifest.pop('exception')
    assert runner.final_result(manifest,0,start=True,three_box=True)==('THREE_BOX_PASS',0)
    manifest['capture_complete']=False
    assert runner.final_result(manifest,0,start=True,three_box=True)==('INCOMPLETE',1)
    manifest.update(capture_complete=True,residuals_after=['foreign-looking residual'])
    assert runner.final_result(manifest,0,start=True,three_box=True)==('TEARDOWN_INCOMPLETE',1)


def test_existing_discovery_node_receives_real_snapshot_response():
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rosbag2_interfaces.srv import Snapshot
    runner=module('simulation')
    context=Context();rclpy.init(context=context,domain_id=177)
    server=rclpy.create_node('snapshot_owner_fixture',context=context)
    client=rclpy.create_node('existing_snapshot_discovery_probe',context=context)
    calls=[]
    accepted=[True]
    def capture(request,response):
        calls.append(request);response.success=accepted[0];return response
    service=server.create_service(Snapshot,'/rosbag2_recorder/snapshot',capture)
    executor=SingleThreadedExecutor(context=context);executor.add_node(server)
    worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
    try:
        assert runner.flush_sensor_snapshot(client,timeout_s=3.)['success']
        assert len(calls)==1
        accepted[0]=False
        assert not runner.flush_sensor_snapshot(client,timeout_s=3.)['success']
        assert len(calls)==2
    finally:
        executor.shutdown(timeout_sec=2.);worker.join(timeout=2.)
        server.destroy_service(service);server.destroy_node();client.destroy_node();rclpy.shutdown(context=context)
    assert not worker.is_alive()


@pytest.mark.parametrize('count',[0,2])
@pytest.mark.parametrize('start',[False,True])
def test_recovery_configuration_is_frozen_and_only_forwarded_to_authorized_driver(case_archive,count,start):
    from dataclasses import asdict
    import hashlib,json
    from test_pickup_recovery_cycle import settings
    runner=module('simulation')
    source=case_archive.directory/'operator_config.json'
    record=dict(schema='pickup_view_recovery_v1',**asdict(settings(count)))
    raw=(json.dumps(record,indent=2)+'\n').encode();source.write_bytes(raw)
    folder=case_archive.directory/'run';folder.mkdir()
    frozen,receipt=runner.freeze_pickup_recovery_config(source,folder)
    case_archive.save('config_receipt',receipt);case_archive.save('config_original_bytes',raw)
    source.write_text('{"changed_after_freeze":true}')
    command=runner.client_command('/run','/evidence',start=start,pickup_recovery_config=frozen)
    case_archive.save('constructed_driver_command',command)
    assert frozen.read_bytes()==raw and receipt['sha256']==hashlib.sha256(raw).hexdigest()
    assert receipt['max_extra_view_motions']==count
    if start:assert command[command.index('--pickup-recovery-config')+1]==str(frozen)
    else:assert '--pickup-recovery-config' not in command and '--start' not in command


@pytest.mark.parametrize('damage',['schema','missing_policy','boolean_count'])
def test_invalid_recovery_policy_never_freezes_an_implicit_production_default(case_archive,damage):
    from dataclasses import asdict
    import json
    from test_pickup_recovery_cycle import settings
    runner=module('simulation');record=dict(schema='pickup_view_recovery_v1',**asdict(settings()))
    if damage=='schema':record['schema']='unknown'
    elif damage=='missing_policy':record.pop('association_policy')
    else:record['max_extra_view_motions']=True
    source=case_archive.directory/'operator_config.json';source.write_text(json.dumps(record))
    folder=case_archive.directory/'run';folder.mkdir();case_archive.save('invalid_input',record)
    with pytest.raises((KeyError,TypeError,ValueError)):runner.freeze_pickup_recovery_config(source,folder)
    assert not (folder/'input_pickup_recovery.json').exists()


def test_explicit_campaign_wall_allowance_does_not_scale_with_box_cap():
    runner=module('simulation')
    assert runner.client_timeout_s(start=True,box_count=10,driver_timeout_s=27000.)==27000.
    assert runner.client_timeout_s(start=True,box_count=3,driver_timeout_s=27000.)==27000.
    assert runner.client_timeout_s(start=False,driver_timeout_s=27000.)==180.
    assert runner.client_timeout_s(start=True,box_count=10)==9000.


@pytest.mark.parametrize('value',[0.,-1.,float('inf'),float('nan')])
def test_campaign_wall_allowance_requires_finite_positive_value(value):
    with pytest.raises(ValueError,match='FINITE_POSITIVE_DRIVER_TIMEOUT_REQUIRED'):
        module('simulation').client_timeout_s(start=True,driver_timeout_s=value)


@pytest.mark.parametrize('start', [False, True])
def test_observed_only_policy_reaches_driver_without_granting_motion(start):
    runner = module('simulation')
    command = runner.client_command('/run', '/evidence', start=start,
                                    map_initialization='observed-only')
    assert command[command.index('--map-initialization') + 1] == 'observed-only'
    assert ('--start' in command) is start
    with pytest.raises(ValueError, match='UNSUPPORTED_MAP_INITIALIZATION'):
        runner.client_command('/run', '/evidence', map_initialization='invalid')


def test_verified_partial_mode_forwards_the_exact_archived_record():
    runner=module('simulation')
    command=runner.client_command('/run','/evidence',start=True,map_initialization='verified-empty',
                                  verified_empty_record='/archived/survey.json')
    assert command[command.index('--verified-empty-record')+1]=='/archived/survey.json'
    assert command[command.index('--map-initialization')+1]=='verified-empty'


@pytest.mark.parametrize('mode,record',[('verified-empty',None),('observed-only','survey.json')])
def test_verified_mode_and_record_cannot_be_silently_mixed(mode,record):
    runner=module('simulation')
    with pytest.raises(ValueError,match='REQUIRED_TOGETHER'):
        runner.client_command('/run','/evidence',map_initialization=mode,verified_empty_record=record)


def test_explicit_skip_diagnostic_cannot_be_labeled_product_success():
    runner=module('simulation')
    manifest=dict(capture_complete=True,residuals_after=[])
    driver=dict(diagnostic_skip_control='held-return')
    assert runner.final_result(manifest,0,start=True,three_box=False,driver=driver)==('SAFE_SKIP_CONTROL_COMPLETE',0)
    assert runner.final_result(manifest,1,start=True,three_box=False,driver=driver)==('INCOMPLETE',1)


def test_physical_reference_keeps_explicit_recovery_stage(tmp_path):
    import json
    capture=module('physics_reference')
    folder=tmp_path/'execution/123_skip_abcdef';folder.mkdir(parents=True)
    name='000_skip_stage.json.gz'
    (folder/name).write_bytes(gzip.compress(json.dumps(dict(stage='RECOVERY_DISPATCH_1')).encode()))
    (folder/'manifest.json').write_text(json.dumps(dict(phase='FAULT',records=[dict(file=name)])))
    assert capture.current_phase(tmp_path)=='123_skip_abcdef:RECOVERY_DISPATCH_1:na'


@pytest.mark.parametrize("extra", [
    ["--sim-engine", "newton", "--start"], ["--sim-engine", "gazebo"], [],
    ["--sim-engine", "newton", "--domain", "7"],
    ["--sim-engine", "newton", "--three-box"],
    ["--sim-engine", "newton", "--newton-entities"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-reference"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "40001"],
    ["--sim-engine", "newton", "--newton-entities", "--newton-arm", "--newton-reference"],
    ["--eval-placement-inset-m", "0.05"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--eval-placement-inset-m", "0.05"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--eval-placement-inset-m", "0.05"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--start",
     "--eval-declared-size", "--eval-placement-inset-m", "-0.05"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--start",
     "--eval-declared-size", "--eval-placement-inset-m", "nan"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--box-count", "2"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--start",
     "--eval-declared-size", "--box-count", "2"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--start",
     "--box-count", "65"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--start",
     "--box-count", "7"],
    ["--sim-engine", "newton", "--newton-cycle", "--newton-arm", "--newton-reference",
     "--newton-clock-steps", "100", "--newton-sensors", "both", "--start",
     "--box-count", "0"],
])
def test_clock_probe_never_admits_motion_or_implicit_engine(monkeypatch, tmp_path, extra):
    import sys
    destination = tmp_path / "run"
    monkeypatch.setattr(sys, "argv", ["simulation.py", "--evidence", str(destination),
                        "--build-receipt", "receipt", "--domain", "88",
                        "--newton-assets", "assets", "--newton-dt-ms", "10",
                        "--newton-clock-steps", "100", *extra])
    with pytest.raises(SystemExit) as result:
        module("simulation").main()
    assert result.value.code == 2
    assert not destination.exists()


@pytest.mark.parametrize('support', [.6, .8])
@pytest.mark.parametrize('coverage', [.6, .8])
def test_gazebo_and_newton_ratio_overrides_match(tmp_path, support, coverage):
    from luggage_description.operation_defaults import resolve_operation
    from luggage_description.operation_ratios import OperationRatios
    from luggage_description.runtime_profile import load_profile
    from luggage_newton.operation import resolved_configuration
    runner = module('simulation')
    profile = runner.ROOT / 'scripts/production/config/observed_cpp_vertical.yaml'
    options = dict(min_support_ratio=support, post_place_min_coverage_ratio=coverage)
    command = runner.simulation_launch_command(profile, tmp_path, '/deps', 'observer', **options)
    overrides = dict(item.split(':=', 1) for item in command if ':=' in item)
    gazebo = resolve_operation('/share', load_profile(overrides.pop('profile_config')), overrides)
    newton = resolved_configuration(profile, tmp_path, **options)
    for config in (gazebo, newton):
        assert config['operation_support_policy'] == 'continuous_plane_contact_v2'
        assert config['operation_elevation_max_age_ms'] == '3600000'
        assert OperationRatios.from_config(config) == OperationRatios(support, coverage)
        assert all(config.sources[key] == 'CLI' for key in options)


def test_gazebo_omitted_ratios_preserve_profile():
    runner = module('simulation')
    command = runner.simulation_launch_command('/profile', '/run', '/deps', 'observer', min_support_ratio=.8)
    assert 'min_support_ratio:=0.8' in command
    assert not any(item.startswith('post_place_min_coverage_ratio:=') for item in command)


def test_newton_inset_flows_to_the_frozen_configuration(monkeypatch, tmp_path):
    import sys
    import types
    seen = {}
    fake = types.ModuleType('newton_clock')
    def run(root, args, residuals, finish):
        seen['inset'] = args.eval_placement_inset_m
        seen['declared'] = args.eval_declared_size
        return None
    fake.run = run
    monkeypatch.setitem(sys.modules, 'newton_clock', fake)
    monkeypatch.setattr(sys, "argv", ["simulation.py", "--evidence", str(tmp_path / "run"),
                        "--sim-engine", "newton",
                        "--build-receipt", "receipt", "--domain", "88",
                        "--newton-assets", "assets", "--newton-dt-ms", "10",
                        "--newton-clock-steps", "100", "--newton-cycle", "--newton-arm",
                        "--newton-reference", "--newton-sensors", "both", "--start",
                        "--eval-declared-size", "--eval-placement-inset-m", "0.05"])
    module("simulation").main()
    assert seen == {'inset': .05, 'declared': True}
    assert not (tmp_path / "run").exists()


@pytest.mark.parametrize('sensor', ['lidar', 'camera', 'both'])
def test_newton_cli_accepts_only_ratio_policy_overrides(tmp_path, monkeypatch, sensor):
    import sys
    import newton_clock
    runner = module('simulation')
    argv = ['simulation.py', '--evidence', str(tmp_path/'run'), '--build-receipt', 'receipt',
            '--sim-engine', 'newton', '--domain', '88', '--newton-assets', 'assets',
            '--newton-clock-steps', '100', '--newton-dt-ms', '10', '--newton-arm',
            '--newton-reference', '--newton-cycle', '--newton-sensors', sensor,
            '--min-support-ratio', '.8', '--post-place-min-coverage-ratio', '1']
    monkeypatch.setattr(newton_clock, 'run', lambda root, args, *_: args)
    monkeypatch.setattr(sys, 'argv', argv)
    args = runner.main()
    assert (args.min_support_ratio, args.post_place_min_coverage_ratio, args.start) == (.8, 1., False)
    monkeypatch.setattr(sys, "argv", argv + ["--eval-declared-size"])
    with pytest.raises(SystemExit):
        runner.main()
    monkeypatch.setattr(sys, "argv", argv + ["--start", "--eval-declared-size"])
    if sensor == "both":
        assert runner.main().eval_declared_size
    else:
        with pytest.raises(SystemExit):
            runner.main()
    for extra in (['--profile-config', 'other.yaml'], ['--observation-sources', 'rgbd']):
        monkeypatch.setattr(sys, 'argv', argv + extra)
        with pytest.raises(SystemExit) as result:
            runner.main()
        assert result.value.code == 2


@pytest.mark.parametrize('flag', ['--min-support-ratio', '--post-place-min-coverage-ratio'])
@pytest.mark.parametrize('invalid', ['.59', '1.01', 'nan', 'inf'])
def test_invalid_ratios_rejected_before_evidence_creation(tmp_path, monkeypatch, flag, invalid):
    import sys
    monkeypatch.setattr(sys, 'argv', ['simulation.py', '--evidence', str(tmp_path/'run'),
                        '--build-receipt', 'receipt', '--semantic-deps', '/deps', flag, invalid])
    with pytest.raises(SystemExit) as result:
        module('simulation').main()
    assert result.value.code == 2
    assert not (tmp_path/'run').exists()


@pytest.mark.parametrize("engine", ["mujoco", "isaaclab"])
def test_environment_uses_measured_cycle_without_kamino_reference(engine, monkeypatch, tmp_path):
    import sys
    import newton_clock
    from simulation_verdict import mode_of, REQUIRED

    runner = module("simulation")
    monkeypatch.setattr(newton_clock, "run", lambda root, args, *rest: args)
    argv = ["simulation.py", "--evidence", str(tmp_path / "world"), "--build-receipt", "receipt",
            "--sim-engine", engine, "--domain", "88", "--newton-assets", "assets",
            "--newton-dt-ms", "10", "--newton-clock-steps", "1000",
            "--newton-cycle", "--newton-arm", "--newton-sensors", "both"]
    for start in (False, True):
        monkeypatch.setattr(sys, "argv", argv + (["--start"] if start else []))
        args = runner.main()
        assert (args.sim_engine, args.start, args.newton_reference) == (engine, start, False)
        mode = mode_of(dict(engine=engine, sensors=args.newton_sensors, start_authorized=start))
        assert mode == ("environment_execution" if start else "ready")
        assert "physics" not in REQUIRED[mode]
    for count in (2, 6):
        monkeypatch.setattr(sys, "argv", argv + ["--start", "--box-count", str(count)])
        assert runner.main().box_count == count
    if engine == "mujoco":
        for count in (7, 30, 100):
            monkeypatch.setattr(sys, "argv", argv + ["--start", "--box-count", str(count)])
            assert runner.main().box_count == count
    bad = (["--newton-reference"], ["--eval-declared-size"])
    if engine != "mujoco":
        bad = (*bad, ["--box-count", "7"])
    for option in bad:
        monkeypatch.setattr(sys, "argv", argv + ["--start", *option])
        with pytest.raises(SystemExit) as error:
            runner.main()
        assert error.value.code == 2


@pytest.mark.parametrize("engine", ["newton", "mujoco", "isaaclab"])
def test_step_engine_wall_budget(engine, monkeypatch, tmp_path):
    import sys
    import newton_clock

    runner = module("simulation")
    monkeypatch.setattr(newton_clock, "run", lambda root, args, *rest: args)
    argv = ["simulation.py", "--evidence", str(tmp_path / "world"), "--build-receipt", "receipt",
            "--sim-engine", engine, "--domain", "88", "--newton-assets", "assets",
            "--newton-dt-ms", "10", "--newton-clock-steps", "1000",
            "--newton-cycle", "--newton-arm", "--newton-sensors", "both"]
    if engine == "newton":
        argv.append("--newton-reference")
    monkeypatch.setattr(sys, "argv", argv + ["--case-disk-limit-gib", "9", "--campaign-disk-limit-gib", "21",
                                            "--campaign-root", str(tmp_path)])
    args = runner.main()
    assert (args.case_disk_limit_gib, args.campaign_disk_limit_gib) == (9, 21)
    assert args.campaign_root == tmp_path
    config = dict(operation_prepare_budget_s=300, operation_execution_budget_s=600)
    for options, seconds in [([], 180), (["--start"], 900), (["--start", "--sim-pickup-truth"], 1800),
                             (["--start", "--driver-timeout-s", "2700"], 2700)]:
        monkeypatch.setattr(sys, "argv", argv + options)
        budget = newton_clock.operation_budget(runner.main(), None, config)
        assert budget.driver_s == seconds
        assert budget.startup_s == 180
        if options:
            assert (budget.prepare_s, budget.execute_s) == (300, 600)
    for options in [["--driver-timeout-s", "500"], *[
            ["--start", "--driver-timeout-s", v] for v in ("nan", "inf", "0", "-1")]]:
        monkeypatch.setattr(sys, "argv", argv + options)
        with pytest.raises(SystemExit):
            runner.main()


@pytest.mark.parametrize("engine", ["newton", "mujoco", "gazebo"])
def test_campaign_root_rejected_before_evidence_creation(engine, tmp_path, monkeypatch, capsys):
    import sys
    evidence = tmp_path/'other/world'
    monkeypatch.setattr(sys, 'argv', ['simulation.py', '--evidence', str(evidence),
        '--sim-engine', engine, '--build-receipt', 'receipt', '--campaign-disk-limit-gib', '100',
        '--campaign-root', str(tmp_path/'campaign')])
    with pytest.raises(SystemExit):
        module('simulation').main()
    assert 'descendant of --campaign-root' in capsys.readouterr().err
    assert not evidence.exists()


@pytest.mark.parametrize("engine", ["newton", "mujoco", "isaaclab", "gazebo"])
def test_pickup_truth_only_on_explicit_started_stepped_cycles(engine, monkeypatch, tmp_path):
    import sys
    import newton_clock

    runner = module("simulation")
    monkeypatch.setattr(newton_clock, "run", lambda root, args, *rest: args)
    argv = ["simulation.py", "--evidence", str(tmp_path / "world"), "--build-receipt", "receipt",
            "--sim-engine", engine, "--domain", "88", "--newton-assets", "assets",
            "--newton-dt-ms", "10", "--newton-clock-steps", "1000",
            "--newton-cycle", "--newton-arm", "--sim-pickup-truth", "--newton-sensors"]
    if engine == "newton":
        argv.insert(1, "--newton-reference")
    invalid = [["both"], ["camera", "--start"], ["lidar", "--start"],
               ["both", "--start", "--eval-declared-size"]]
    if engine == "gazebo":
        invalid.append(["both", "--start"])
    else:
        monkeypatch.setattr(sys, "argv", argv + ["both", "--start"])
        assert runner.main().sim_pickup_truth
    for options in invalid:
        monkeypatch.setattr(sys, "argv", argv + options)
        with pytest.raises(SystemExit) as error:
            runner.main()
        assert error.value.code == 2
    assert not (tmp_path / "world").exists()


@pytest.mark.parametrize('flag,expected', [(None, []), ('0', []), ('1', [dict(settle_timeout=120.)])])
def test_motion_wait_bound_requires_explicit_simulation_truth(monkeypatch, flag, expected):
    from types import SimpleNamespace
    from luggage_sim_runtime import newton_operation_launch as launch

    if flag is None:
        monkeypatch.delenv('ELFIN_SIM_PICKUP_TRUTH', raising=False)
    else:
        monkeypatch.setenv('ELFIN_SIM_PICKUP_TRUTH', flag)
    nodes = launch.production_nodes
    monkeypatch.setattr(launch, 'Node', lambda **settings: settings)
    monkeypatch.setattr(nodes, 'moveit_config', lambda robot: SimpleNamespace(to_dict=dict,
        planning_pipelines={'ompl': {'elfin_arm': {'longest_valid_segment_fraction': .01}}}))
    monkeypatch.setattr(nodes, 'move_group', lambda *args, **kwargs: {})
    monkeypatch.setattr(nodes, 'validate_route', lambda *args: {})
    monkeypatch.setattr(nodes, 'simulation_motion_nodes', lambda *args: ({}, {'parameters': []}))
    _, _, motion, _ = launch._motion_nodes({}, dict(robot_description='', robot_description_semantic='',
                                                   frame_scene_revision=0))
    assert motion['parameters'] == [dict(operation_exploration_uld_guard=True), *expected]


@pytest.mark.parametrize('error', [KeyboardInterrupt(), RuntimeError('monitor stopped')])
def test_abort_flushes_live_recorder_once_before_teardown(tmp_path, monkeypatch, error):
    import json
    from types import SimpleNamespace
    runner = module('simulation')
    calls = []
    manifest = dict(missing=[], capture_complete=False, residuals_after=[])
    bag = SimpleNamespace(poll=lambda: None)
    probe = object()
    monkeypatch.setattr(runner, 'flush_sensor_snapshot',
                        lambda node: calls.append(node) or dict(success=True))
    runner.record_session_abort(tmp_path, manifest, error, bag, probe)
    assert calls == [probe]
    assert json.loads((tmp_path/'snapshot.json').read_text()) == {'success': True}
    assert manifest['snapshot_exit_code'] == 0
    assert runner.final_result(manifest, 1, start=True, three_box=False) == (
        ('CANCELLED', 130) if isinstance(error, KeyboardInterrupt) else ('INCOMPLETE', 1))


@pytest.mark.parametrize('error', [KeyboardInterrupt(), TimeoutError('no reply')])
def test_abort_during_final_snapshot_retains_failure_without_retry(tmp_path, monkeypatch, error):
    import json
    from types import SimpleNamespace
    runner = module('simulation')
    calls = []
    manifest = dict(missing=[])
    def interrupted(node):
        calls.append(node)
        raise error
    monkeypatch.setattr(runner, 'flush_sensor_snapshot', interrupted)
    with pytest.raises(type(error)):
        runner.final_sensor_snapshot(tmp_path, manifest, 'probe')
    runner.record_session_abort(tmp_path, manifest, error, SimpleNamespace(poll=lambda: None), 'probe')
    assert calls == ['probe']
    assert manifest['snapshot_exit_code'] == 1 and manifest['missing']
    assert json.loads((tmp_path/'snapshot.json').read_text())['success'] is False
