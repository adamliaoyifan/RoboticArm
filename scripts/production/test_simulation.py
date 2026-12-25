"""Motion authorization, workload, input and evidence contracts."""
from pathlib import Path
import json
import sys
import pytest

from luggage_description.runtime_profile import frozen_profile_bytes
from luggage_sim_runtime.driver_command import client_command, newton_driver_command
from luggage_sim_runtime.supervision import client_timeout_s
from pickup_continuation_fixtures import case_archive
import newton_clock
import simulation
from simulation_verdict import REQUIRED, mode_of


def test_worker_residuals_survive_a_lost_bridge(tmp_path, monkeypatch):
    processes = [
        ("python3", "-u", "-m", "luggage_newton.sensors", "camera"),
        ("python3", "-m", "luggage_newton.operation"),
        ("python3", "-u", "-m", "luggage_newton.bridge"),
        ("python3", "/prefix/luggage_newton/physics_worker.py"),
        ("bash", "-c", "python -m luggage_newton.operation"),
        ("python3", "analysis.py"),
    ]
    for pid, args in enumerate(processes, 100):
        proc = tmp_path / str(pid)
        proc.mkdir()
        (proc / "cmdline").write_bytes(b"\0".join(arg.encode() for arg in args))
    with monkeypatch.context() as patch:
        patch.setattr(simulation, "Path", lambda value: tmp_path if value == "/proc" else Path(value))
        patch.setattr(simulation.os, "getpid", lambda: 12)
        assert [row.split()[0] for row in simulation.residuals()] == ["100", "101", "102", "103"]


def stage(source, folder):
    path = folder/'input_profile.yaml'
    path.write_bytes(frozen_profile_bytes(source))
    return path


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
    staged = stage(leaf, evidence)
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
    staged = stage(source, tmp_path)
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
    staged = stage(site, tmp_path)
    frozen = resolve_hardware_arm('/share', load_profile(staged), {})
    assert frozen['operation_search_mode'] == 'legacy'
    assert frozen.digest == original.digest


def test_readiness_never_forwards_motion_or_cycle_flags():
    command=client_command('/run','/evidence',three_box=True,prepick_replans=2)
    assert command[0] == sys.executable and Path(command[1]).is_file()
    assert command[1].endswith('/luggage_sim_runtime/joint_operation_sim_driver.py')
    assert command[2:4] == ['--sim-engine', 'mujoco']
    assert '--start' not in command and '--three-box' not in command
    assert '--prepick-replans' not in command
    assert client_timeout_s(start=False,three_box=True)==180.


def test_newton_surface_survey_requires_packaged_preset(tmp_path):
    source = Path(__file__).with_name('config') / 'entry_survey_surface.json'
    assert simulation.newton_entry_survey_allowed(source)
    frozen, _ = simulation.freeze_entry_survey_config(source, tmp_path)
    assert frozen.read_bytes() == source.read_bytes()
    assert not simulation.newton_entry_survey_allowed(frozen.rename(tmp_path / source.name))


def test_entry_survey_is_frozen_forwarded_and_budgeted_once(tmp_path):
    import json
    import hashlib
    from dataclasses import asdict
    from luggage_sim_runtime.entry_survey import EntrySurveySettings
    source=tmp_path/'source.json'
    source.write_text(json.dumps(asdict(EntrySurveySettings())))
    target, receipt=simulation.freeze_entry_survey_config(source,tmp_path)
    assert target.read_bytes()==source.read_bytes()
    assert receipt['sha256']==hashlib.sha256(source.read_bytes()).hexdigest()
    command=client_command('/run','/evidence',start=True,map_initialization='observed-only',
                                  entry_survey_config=target,entry_survey_only=True)
    assert command[command.index('--entry-survey-config')+1]==str(target)
    assert '--entry-survey-only' in command
    assert client_timeout_s(start=True,box_count=3,entry_survey_receipt=receipt)==3300.
    assert client_timeout_s(start=False,entry_survey_receipt=receipt)==180.
    assert client_timeout_s(start=True,driver_timeout_s=700,entry_survey_receipt=receipt)==700
    with pytest.raises(ValueError,match='OBSERVED_OR_VERIFIED'):
        client_command('/run','/evidence',start=True,map_initialization='declared-empty',entry_survey_config=target)


def test_three_box_reaches_actual_driver_with_capture_and_full_budget():
    command=client_command('/run','/evidence',start=True,three_box=True,
        failure_hold_s=25.,prepick_replans=1,view_poses='/view.json')
    assert '--start' in command and '--three-box' in command
    assert command[command.index('--failure-hold-s')+1]=='25.0'
    assert command[command.index('--prepick-replans')+1]=='1'
    assert command[command.index('--view-poses')+1]=='/view.json'
    assert client_timeout_s(start=True,three_box=True,prepick_replans=1)==4650.


def test_explicit_campaign_wall_allowance_does_not_scale_with_box_cap():
    assert client_timeout_s(start=True,box_count=10,driver_timeout_s=27000.)==27000.
    assert client_timeout_s(start=True,box_count=3,driver_timeout_s=27000.)==27000.
    assert client_timeout_s(start=False,driver_timeout_s=27000.)==180.
    assert client_timeout_s(start=True,box_count=10)==9000.


@pytest.mark.parametrize('value',[0.,-1.,float('inf'),float('nan')])
def test_campaign_wall_allowance_requires_finite_positive_value(value):
    with pytest.raises(ValueError,match='FINITE_POSITIVE_DRIVER_TIMEOUT_REQUIRED'):
        client_timeout_s(start=True,driver_timeout_s=value)


@pytest.mark.parametrize('start', [False, True])
def test_observed_only_policy_reaches_driver_without_granting_motion(start):
    command = client_command('/run', '/evidence', start=start,
                                    map_initialization='observed-only')
    assert command[command.index('--map-initialization') + 1] == 'observed-only'
    assert ('--start' in command) is start
    with pytest.raises(ValueError, match='UNSUPPORTED_MAP_INITIALIZATION'):
        client_command('/run', '/evidence', map_initialization='invalid')


def test_verified_partial_mode_forwards_the_exact_archived_record():
    command=client_command('/run','/evidence',start=True,map_initialization='verified-empty',
                                  verified_empty_record='/archived/survey.json')
    assert command[command.index('--verified-empty-record')+1]=='/archived/survey.json'
    assert command[command.index('--map-initialization')+1]=='verified-empty'


@pytest.mark.parametrize('mode,record',[('verified-empty',None),('observed-only','survey.json')])
def test_verified_mode_and_record_cannot_be_silently_mixed(mode,record):
    with pytest.raises(ValueError,match='REQUIRED_TOGETHER'):
        client_command('/run','/evidence',map_initialization=mode,verified_empty_record=record)


@pytest.mark.parametrize('count',[0,2])
@pytest.mark.parametrize('start',[False,True])
def test_recovery_configuration_is_frozen_and_only_forwarded_to_authorized_driver(case_archive, count, start, monkeypatch):
    from dataclasses import asdict
    from types import SimpleNamespace
    from luggage_sim_runtime import operation_pickup
    from test_pickup_recovery_cycle import settings
    path = case_archive.directory/'operator_config.json'
    raw = json.dumps(dict(schema='pickup_view_recovery_v1', **asdict(settings(count)))).encode()
    path.write_bytes(raw)
    command = client_command('/run', '/evidence', start=start, pickup_recovery_config=path)
    if not start:
        assert '--pickup-recovery-config' not in command and '--start' not in command
        return
    archived = {}
    host = SimpleNamespace(record=archived.__setitem__, create_client=lambda *_: None)
    monkeypatch.delenv('ELFIN_SUCTION_INPUT_CAPTURE', raising=False)
    monkeypatch.setattr(operation_pickup, 'ActionClient', lambda *_: None)
    config = command[command.index('--pickup-recovery-config')+1]
    pickup = operation_pickup.ObservedPickupPreparation(host, config)
    path.write_text('{}')
    assert archived['pickup_recovery_config.json'] == raw
    assert pickup.settings.max_extra_view_motions == count


@pytest.mark.parametrize('damage', ['schema','missing_policy','boolean_count'])
def test_invalid_recovery_policy_never_freezes_an_implicit_production_default(case_archive, damage, monkeypatch):
    from dataclasses import asdict
    from types import SimpleNamespace
    from luggage_sim_runtime.operation_pickup import ObservedPickupPreparation
    from test_pickup_recovery_cycle import settings
    record = dict(schema='pickup_view_recovery_v1', **asdict(settings()))
    if damage == 'schema':
        record['schema'] = 'unknown'
    elif damage == 'missing_policy':
        record.pop('association_policy')
    else:
        record['max_extra_view_motions'] = True
    path = case_archive.directory/'operator_config.json'
    path.write_text(json.dumps(record))
    monkeypatch.delenv('ELFIN_SUCTION_INPUT_CAPTURE', raising=False)
    archived = {}
    with pytest.raises((KeyError, TypeError, ValueError)):
        ObservedPickupPreparation(SimpleNamespace(record=archived.__setitem__), path)
    assert archived == {}


def inputs(tmp_path):
    return ['--evidence', str(tmp_path/'world'), '--build-receipt', 'receipt', '--newton-assets', 'assets']


def cycle(tmp_path):
    return inputs(tmp_path) + ['--newton-clock-steps', '2500', '--newton-cycle', '--newton-arm', '--newton-sensors']


def test_default_engine_and_motion_boundary(tmp_path, monkeypatch):
    monkeypatch.setattr(newton_clock, 'run', lambda root, args, *_: args)
    args = simulation.main(inputs(tmp_path) + ['--newton-clock-steps', '250'])
    assert args.sim_engine == 'mujoco' and args.domain == 88
    assert not args.start and not args.sim_pickup_truth and not args.newton_arm
    assert args.newton_sensors is None and not (tmp_path/'world').exists()


@pytest.mark.parametrize('flags', [
    ['--sim-engine', 'gazebo'], ['--sim-engine', 'newton'], ['--sim-engine', 'isaaclab'],
    ['--newton-reference'], ['--newton-entities'], ['--domain', '7'], ['--preload'],
    ['--preload-scene', 'scene.sdf'], ['--stack14'], ['--eval-declared-size'],
    ['--eval-placement-inset-m', '.05'], ['--profile-config', 'unknown.yaml'],
    ['--newton-clock-steps', '0'], ['--newton-clock-steps', '10001'],
    ['--start'], ['--box-count', '3'], ['--newton-cycle'], ['--newton-sensors', 'both'],
    ['--sim-pickup-truth'], ['--driver-timeout-s', '60'],
])
def test_unsupported_sessions_never_start(tmp_path, flags):
    with pytest.raises(SystemExit) as exc:
        simulation.main(inputs(tmp_path) + ['--newton-clock-steps', '1', *flags])
    assert exc.value.code == 2 and not (tmp_path/'world').exists()


@pytest.mark.parametrize('sensor', ['lidar', 'camera', 'both'])
def test_newton_cli_accepts_only_ratio_policy_overrides(tmp_path, sensor):
    argv = cycle(tmp_path) + [sensor, '--min-support-ratio', '.8', '--post-place-min-coverage-ratio', '1']
    args = simulation.parse_args(argv)
    assert (args.min_support_ratio, args.post_place_min_coverage_ratio, args.start) == (.8, 1., False)
    for extra in (['--eval-declared-size'], ['--start', '--eval-declared-size'], ['--execution-budget', '1']):
        with pytest.raises(SystemExit):
            simulation.parse_args(argv + extra)


@pytest.mark.parametrize('flag', ['--min-support-ratio', '--post-place-min-coverage-ratio'])
@pytest.mark.parametrize('invalid', ['.59', '1.01', 'nan', 'inf'])
def test_invalid_ratios_rejected_before_evidence_creation(tmp_path, flag, invalid):
    with pytest.raises(SystemExit) as result:
        simulation.main(cycle(tmp_path) + ['both', flag, invalid])
    assert result.value.code == 2 and not (tmp_path/'world').exists()


def test_environment_uses_measured_cycle_without_kamino_reference(tmp_path):
    for start in (False, True):
        args = simulation.parse_args(cycle(tmp_path) + ['both'] + (['--start'] if start else []))
        assert args.start is start and not args.sim_pickup_truth
        mode = mode_of(dict(engine=args.sim_engine, sensors=args.newton_sensors, start_authorized=start))
        assert mode == ('environment_execution' if start else 'ready')
        assert 'physics' not in REQUIRED[mode]
    for count in (1, 2, 6, 7, 30, 100):
        args = simulation.parse_args(cycle(tmp_path) + ['both', '--start', '--box-count', str(count)])
        assert args.box_count == count and not args.until_saturation


def test_step_engine_wall_budget(tmp_path):
    argv = cycle(tmp_path) + ['both', '--case-disk-limit-gib', '9', '--campaign-disk-limit-gib', '21',
                             '--campaign-root', str(tmp_path)]
    args = simulation.parse_args(argv)
    assert (args.case_disk_limit_gib, args.campaign_disk_limit_gib) == (9, 21)
    assert args.campaign_root == tmp_path
    config = dict(operation_prepare_budget_s=300, operation_execution_budget_s=600)
    for options, seconds in [([], 180), (['--start'], 900), (['--start', '--sim-pickup-truth'], 1800),
                             (['--start', '--driver-timeout-s', '2700'], 2700)]:
        budget = newton_clock.operation_budget(simulation.parse_args(argv + options), None, config)
        assert budget.driver_s == seconds and budget.startup_s == 180
        if options:
            assert (budget.prepare_s, budget.execute_s) == (300, 600)
    for value in ('nan', 'inf', '0', '-1'):
        with pytest.raises(SystemExit):
            simulation.parse_args(argv + ['--start', '--driver-timeout-s', value])


def test_campaign_root_rejected_before_evidence_creation(tmp_path, capsys):
    with pytest.raises(SystemExit):
        simulation.main(cycle(tmp_path) + ['both', '--campaign-root', str(tmp_path/'other')])
    assert 'descendant of --campaign-root' in capsys.readouterr().err
    assert not (tmp_path/'world').exists()


def test_pickup_truth_only_on_explicit_started_stepped_cycles(tmp_path):
    argv = cycle(tmp_path)
    for options in (['both'], ['lidar','--start'], ['camera','--start']):
        with pytest.raises(SystemExit):
            simulation.main(argv + options + ['--sim-pickup-truth'])
    assert simulation.parse_args(argv + ['both', '--start', '--sim-pickup-truth']).sim_pickup_truth
    assert not (tmp_path/'world').exists()


@pytest.mark.parametrize('ms', [5, 10])
def test_uncapped_driver_requires_explicit_research_authorization(tmp_path, ms):
    argv = inputs(tmp_path) + ['--newton-dt-ms', str(ms), '--until-saturation']
    enable = ['--start', '--sim-pickup-truth']
    for bad in ([], enable[:1], enable[1:], enable + ['--box-count', '9999'],
                enable + ['--newton-sensors', 'lidar'], enable + ['--driver-timeout-s', 'nan']):
        with pytest.raises(SystemExit):
            simulation.main(argv + bad)
    args = simulation.parse_args(argv + enable)
    assert args.box_count is None and args.newton_cycle and args.newton_arm and args.newton_sensors == 'both'
    assert args.driver_timeout_s == args.newton_clock_steps * ms / 1000 == 21600
    command = newton_driver_command(tmp_path, start=True, box_count=args.box_count)
    assert '--until-saturation' in command and '--box-count' not in command
    assert command[command.index('--failure-hold-s') + 1] == '25.0'
    assert not (tmp_path/'world').exists()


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
