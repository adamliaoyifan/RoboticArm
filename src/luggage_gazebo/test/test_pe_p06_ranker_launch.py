"""Expand the actual profile and Prepare parameter maps without running a simulator."""
import hashlib
import json
from pathlib import Path

import pytest
import yaml
from launch_ros.utilities import evaluate_parameters, normalize_parameters

from luggage_sim_runtime import operation_launch
from ranker_release_fixture import release_files
from test_operation_launch import _sim_world_context


def compose(monkeypatch, config):
    monkeypatch.setattr(operation_launch, 'Node', lambda **kwargs: kwargs)
    return operation_launch.operation_composition(
        config, '<robot name="test"><link name="world"/></robot>', '<robot name="test"/>')[0]


@pytest.mark.parametrize('search', ['batched', 'canonical'])
@pytest.mark.parametrize('placement', ['legacy', 'priority'])
@pytest.mark.parametrize('mode', ['native', 'learned', 'hybrid'])
def test_profile_to_prepare_only(tmp_path, monkeypatch, search, placement, mode):
    launch, ctx = _sim_world_context()
    runtime = dict(operation_search_mode=search, operation_placement_policy=placement,
                   operation_position_ranker=mode, operation_atlas_mode='disabled',
                   operation_run_dir=str(tmp_path / 'run'))
    if mode != 'native':
        scene = launch._default_launch_values()['scene_tf_config']
        runtime['operation_policy_weights'] = release_files(tmp_path / 'release', scene)
    profile = tmp_path / 'profile.yaml'
    profile.write_text(yaml.safe_dump({'runtime': runtime}))
    ctx.launch_configurations['profile_config'] = str(profile)
    cfg = launch._resolved_launch_config(ctx)
    nodes = compose(monkeypatch, cfg)
    [prepare] = [n for n in nodes if n['name'] == 'joint_operation_prepare']
    params = evaluate_parameters(ctx, normalize_parameters(prepare['parameters']))[1]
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
    launch, ctx = _sim_world_context()
    ctx.launch_configurations.update(operation_search_mode=search, operation_position_ranker=mode,
                                     operation_run_dir=str(tmp_path / 'run'))
    with pytest.raises(ValueError, match='REQUIRES_BATCHED'):
        compose(monkeypatch, launch._resolved_launch_config(ctx))
    assert not (tmp_path / 'run').exists()


def test_native_override_clears_only_inherited_weights(tmp_path, monkeypatch):
    launch, ctx = _sim_world_context()
    profile = tmp_path / 'profile.yaml'
    profile.write_text('operation_position_ranker: learned\noperation_policy_weights: /old/model.safetensors\n')
    ctx.launch_configurations.update(profile_config=str(profile), operation_position_ranker='native')
    assert launch._resolved_launch_config(ctx)['operation_policy_weights'] == ''
    ctx.launch_configurations['operation_policy_weights'] = '/explicit/model.safetensors'
    with pytest.raises(ValueError, match='NATIVE_FORBIDS_POLICY_WEIGHTS'):
        compose(monkeypatch, launch._resolved_launch_config(ctx))
