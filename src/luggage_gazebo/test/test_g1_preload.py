"""Exercise the installed launch graph without starting its processes."""
import json
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.utilities import perform_substitutions

from luggage_description.scene_tf_config_utils import default_scene_tf_config_path
from luggage_gazebo.preload import freeze_preload
from test_gazebo_operation_launch import _sim_world_context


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
