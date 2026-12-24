"""Expand the actual profile and Prepare parameter maps without running a simulator."""
import hashlib
import json
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters

from luggage_description.operation_defaults import operation_defaults, resolve_operation
from luggage_description.runtime_profile import load_profile
from luggage_planning.deploy.ranker_launch import ranker_overrides
from luggage_sim_runtime import operation_launch
from ranker_release_fixture import release_files


SHARE = get_package_share_directory('luggage_description')


def compose(monkeypatch, config):
    monkeypatch.setattr(operation_launch, 'Node', lambda **kwargs: kwargs)
    return operation_launch.operation_composition(
        config, '<robot name="test"><link name="world"/></robot>', '<robot name="test"/>')[0]


@pytest.mark.parametrize('search', ['batched', 'canonical'])
@pytest.mark.parametrize('placement', ['legacy', 'priority'])
@pytest.mark.parametrize('mode', ['native', 'learned', 'hybrid'])
def test_profile_to_prepare_only(tmp_path, monkeypatch, search, placement, mode):
    runtime = dict(operation_search_mode=search, operation_placement_policy=placement,
                   operation_position_ranker=mode, operation_atlas_mode='disabled',
                   operation_run_dir=str(tmp_path / 'run'))
    if mode != 'native':
        scene = operation_defaults(SHARE)['scene_tf_config']
        runtime['operation_policy_weights'] = release_files(tmp_path / 'release', scene)
    profile = tmp_path / 'profile.yaml'
    profile.write_text(yaml.safe_dump({'runtime': runtime}))
    cfg = resolve_operation(SHARE, load_profile(profile), {})
    nodes = compose(monkeypatch, cfg)
    [prepare] = [n for n in nodes if n['name'] == 'joint_operation_prepare']
    params = evaluate_parameters(LaunchContext(), normalize_parameters(prepare['parameters']))[1]
    assert params['search_mode'] == search and params['placement_policy'] == placement
    assert all('position_ranker' not in p for n in nodes if n != prepare
               for p in n['parameters'] if isinstance(p, dict))
    receipt = json.loads((tmp_path / 'run/launch.json').read_text())
    if mode == 'native':
        assert 'position_ranker' not in params and 'position_ranking' not in receipt
    else:
        weights = Path(runtime['operation_policy_weights'])
        expected = dict(position_ranker=mode, policy_weights=str(weights),
                        policy_weights_sha256=hashlib.sha256(weights.read_bytes()).hexdigest(),
                        policy_manifest_sha256=hashlib.sha256(weights.with_name('model.json').read_bytes()).hexdigest())
        assert {key: params[key] for key in expected} == receipt['position_ranking'] == expected


@pytest.mark.parametrize('search', ['legacy', 'shared', 'joint'])
@pytest.mark.parametrize('mode', ['learned', 'hybrid'])
def test_unsupported_search_refuses_before_creating_nodes(tmp_path, monkeypatch, search, mode):
    overrides = dict(operation_search_mode=search, operation_position_ranker=mode,
                     operation_run_dir=str(tmp_path / 'run'))
    with pytest.raises(ValueError, match='REQUIRES_BATCHED'):
        compose(monkeypatch, resolve_operation(SHARE, {}, overrides))
    assert not (tmp_path / 'run').exists()


def test_native_override_clears_only_inherited_weights(tmp_path, monkeypatch):
    profile = tmp_path / 'profile.yaml'
    profile.write_text('operation_position_ranker: learned\noperation_policy_weights: /old/model.safetensors\n')
    inherited = load_profile(profile)
    assert resolve_operation(SHARE, inherited, ranker_overrides('native', None))['operation_policy_weights'] == ''
    overrides = ranker_overrides('native', '/explicit/model.safetensors')
    with pytest.raises(ValueError, match='NATIVE_FORBIDS_POLICY_WEIGHTS'):
        compose(monkeypatch, resolve_operation(SHARE, inherited, overrides))
