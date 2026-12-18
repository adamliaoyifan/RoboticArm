"""Exercise the installed launch graph and first observed task without starting its processes."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.utilities import perform_substitutions

from luggage_description.scene_tf_config_utils import default_scene_tf_config_path
from luggage_sim_runtime.entry_survey import EntrySurveySettings, run_entry_survey
from luggage_gazebo.preload import freeze_preload
from test_entry_survey import Ports, snapshot
from test_operation_launch import _sim_world_context
from test_operation_sim_driver import capture_host, driver_module, measured_plan


ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'scripts/production/config'
PROFILE = Path(get_package_share_directory('luggage_gazebo')) / 'config/joint_operation.profile.yaml'


@pytest.mark.parametrize('layout', [None, 'f0', 'f1', 'f2'])
def test_one_container_before_sensing_and_no_world_data_in_planner(tmp_path, monkeypatch, layout):
    launch, context = _sim_world_context()
    context.launch_configurations['operation_run_dir'] = str(tmp_path / 'run')
    if layout:
        spec = freeze_preload(CONFIG/f'preload_{layout}.json', ROOT/'research/packing_newton/fixtures/manifest.json',
                              PROFILE, tmp_path / 'reset')
        context.launch_configurations['preload_world'] = spec['world']
    monkeypatch.setattr(launch, '_check_renderer', lambda: None)
    monkeypatch.setattr(launch, '_require_semantic_assets', lambda *args: None)
    monkeypatch.setattr(launch, '_semantic_pydeps_env', lambda cfg: ('/deps', []))
    created, sequences = [], []
    node = launch.Node

    def capture(**kwargs):
        if kwargs.get('executable') == 'create':
            args = kwargs['arguments']
            created.append(args[args.index('-name') + 1])
        if kwargs.get('executable') == 'pickup_box_spawner_node.py':
            sequences.append(kwargs['parameters'][0]['sequence_ids'])
        return node(**kwargs)

    monkeypatch.setattr(launch, 'Node', capture)
    actions = launch._launch_setup(context)
    gz, = [a for a in actions if isinstance(a, IncludeLaunchDescription) and 'gz_args' in dict(a.launch_arguments)]
    world_arg = dict(gz.launch_arguments)['gz_args']
    if not isinstance(world_arg, str):
        world_arg = perform_substitutions(context, world_arg)
    assert created.count('airport_container_real') == (0 if layout else 1)
    assert sequences == ([['inch20', 'carryon']] if layout else [['carryon']])
    assert (spec['world'] if layout else 'airport_loading.sdf') in world_arg
    runtime = (tmp_path/'run/launch.json').read_text()
    assert 'g1_fixture_' not in runtime and 'preload_world' not in runtime
    assert not json.loads(runtime)['startup_authorizes_motion']
    if layout:
        assert spec['world'] not in runtime and 'old_boxes' not in runtime


def test_launch_refuses_scene_drift_with_same_container_pose(tmp_path, monkeypatch):
    spec = freeze_preload(CONFIG/'preload_f0.json', ROOT/'research/packing_newton/fixtures/manifest.json',
                          PROFILE, tmp_path / 'reset')
    scene = tmp_path / 'different.yaml'
    scene.write_bytes(Path(default_scene_tf_config_path()).read_bytes() + b'\n# different revision\n')
    launch, context = _sim_world_context()
    context.launch_configurations.update(operation_run_dir=str(tmp_path / 'run'),
                                         preload_world=spec['world'], scene_tf_config=str(scene))
    monkeypatch.setattr(launch, '_check_renderer', lambda: None)
    monkeypatch.setattr(launch, '_require_semantic_assets', lambda *args: None)
    monkeypatch.setattr(launch, '_semantic_pydeps_env', lambda cfg: ('/deps', []))
    with pytest.raises(ValueError, match='PRELOAD_SCENE_MISMATCH'):
        launch._launch_setup(context)


@pytest.mark.parametrize('task', ['floor', 'stack'])
@pytest.mark.parametrize('survey_only', [True, False])
def test_first_sensor_snapshot_before_any_new_arrival(tmp_path, monkeypatch, task, survey_only):
    module = driver_module()
    ports = Ports([None, snapshot(revision=1), snapshot((3,), revision=2)])
    observed, tasks, events = [], [], []

    def survey(driver):
        assert driver.box_ledger.report()['presented'] == 0
        result = run_entry_survey(ports, EntrySurveySettings.load(driver.args.entry_survey_config))
        assert result.volume.states[3] == 0
        observed.append(result.source.map_revision)

    def call(client, request, name, *args):
        assert observed == [2]
        events.append(name)
        return SimpleNamespace(success=True)

    def plan(*, task_mode):
        tasks.append(task_mode)
        return measured_plan('plan-'+str(len(tasks))), None, SimpleNamespace(instance_id='measured')

    def execute(*args):
        source = SimpleNamespace(epoch=1, map_revision=2+len(tasks))
        return SimpleNamespace(result=SimpleNamespace(success=True, motion_terminal=True, may_have_payload=False,
                                                       final_map_source=source))

    monkeypatch.setattr('luggage_sim_runtime.operation_entry_survey.initialize_with_entry_survey', survey)
    args = SimpleNamespace(start=True, run_dir=tmp_path/'runtime', failure_hold_s=0., entry_survey_only=survey_only,
        entry_survey_config=CONFIG/'entry_survey_v2.json', box_count=2, first_placement_task=task)
    host = SimpleNamespace(args=args, failure_capture=None, completed_boxes=[], stages=[], readiness=lambda: None,
        stage=lambda name, fn, **kw: fn(), flush=lambda **kw: None, spawn='spawn', finalize='finalize', call=call,
        plan=plan, execute_prepared=execute, rotate_capture=lambda: None, capture_failure_state=lambda: [],
        return_to_pick_observation=lambda *a, **kw: None, sensor_diagnostics={}, domain=None, images={}, joint=None)
    assert module.OperationSimDriver.run(capture_host(module, host)) == 0
    assert [row[0] for row in ports.events] == ['begin', 'capture', 'observe', 'capture', 'return', 'capture']
    assert tasks == ([] if survey_only else [task, None])
    assert events == ([] if survey_only else ['physics_spawn', 'physics_finalize']*2)
    assert host.box_ledger.report()['loaded_indices'] == ([] if survey_only else [1, 2])
    assert set(host.box_ledger.presented) == (set() if survey_only else {'arrival-001', 'arrival-002'})
