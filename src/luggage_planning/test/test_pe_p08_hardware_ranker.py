"""Project hardware releases through the nested profile without starting devices."""
import hashlib
import json
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters

from ranker_release_fixture import release_files
from test_pe_p07_hardware_launch import expand


def release(tmp_path, sign=1):
    scene = Path(get_package_share_directory('luggage_description')) / 'config/scene_tf_deploy_update.yaml'
    return release_files(tmp_path / 'release', str(scene), sign)


@pytest.mark.parametrize('owner', ['local', 'external'])
@pytest.mark.parametrize('search', ['batched', 'canonical'])
@pytest.mark.parametrize('mode,sign', [('learned', -1), ('learned', 1), ('hybrid', 1)])
def test_plan_only_selects_one_verified_release(tmp_path, owner, search, mode, sign):
    run = tmp_path / 'operation'
    weights = release(tmp_path, sign)
    executor, nodes = expand(operation_run_dir=str(run), map_owner=owner, plan_only='true',
                             operation_search_mode=search, operation_position_ranker=mode,
                             operation_policy_weights=weights)
    expected = dict(position_ranker=mode, policy_weights=weights,
                    policy_weights_sha256=hashlib.sha256(Path(weights).read_bytes()).hexdigest(),
                    policy_manifest_sha256=hashlib.sha256(Path(weights).with_name('model.json').read_bytes()).hexdigest())
    [params] = evaluate_parameters(LaunchContext(), normalize_parameters([nodes['joint_operation_prepare'][-1]]))
    receipt = json.loads((run / 'launch.json').read_text())
    assert {k: params[k] for k in expected} == receipt['position_ranking'] == expected
    assert not any(expected.keys() & p.keys() for p in nodes['motion_planner'] if isinstance(p, dict))
    assert ('uld_occ_observer' in nodes) == (owner == 'local')
    assert not executor and nodes['vacuum_controller']['backend'] == 'stub'
    assert not nodes['move_group']['allow_trajectory_execution'] and not receipt['startup_authorizes_motion']


@pytest.mark.parametrize('owner', ['local', 'external'])
def test_hardware_defaults_inheritance_and_rollback(tmp_path, owner):
    run = tmp_path / 'default'
    expand(operation_run_dir=str(run), map_owner=owner, plan_only='true')
    default = json.loads((run / 'launch.json').read_text())
    assert default['search_mode'] == default['placement_policy'] == 'legacy'
    assert 'position_ranking' not in default
    profile = tmp_path / 'profile.yaml'
    profile.write_text(yaml.safe_dump(dict(operation_position_ranker='learned', operation_policy_weights=release(tmp_path),
                                           operation_search_mode='batched', operation_placement_policy='priority',
                                           plan_only=True, map_owner=owner)))
    executor, nodes = expand(operation_run_dir=str(tmp_path / 'profile'), profile_config=str(profile))
    selected = json.loads((tmp_path / 'profile/launch.json').read_text())
    assert not executor and selected['position_ranking']['position_ranker'] == 'learned'
    assert selected['placement_policy'] == 'priority'
    Path(selected['position_ranking']['policy_weights']).unlink()
    executor, nodes = expand(operation_run_dir=str(tmp_path / 'native'), profile_config=str(profile),
                             operation_position_ranker='native')
    assert not executor and 'position_ranker' not in nodes['joint_operation_prepare'][-1]


@pytest.mark.parametrize('fault,reason', [
    ('legacy', 'REQUIRES_BATCHED'), ('missing', 'POLICY_RELEASE_REQUIRED'),
    ('geometry', 'MISMATCH_GEOMETRY'), ('digest', 'MISMATCH_WEIGHTS_SHA256'),
    ('native', 'NATIVE_FORBIDS_POLICY_WEIGHTS'),
])
def test_refuses_before_composition(tmp_path, fault, reason):
    weights = Path(release(tmp_path))
    options = {} if fault == 'legacy' else {'operation_search_mode': 'canonical'}
    if fault == 'missing':
        weights.unlink()
    elif fault == 'geometry':
        manifest = weights.with_name('model.json')
        data = json.loads(manifest.read_text())
        manifest.write_text(json.dumps(dict(data, geometry='0' * 64)))
    elif fault == 'digest':
        weights.write_bytes(b'changed after export')
    run = tmp_path / 'operation'
    with pytest.raises(ValueError, match=reason):
        expand(operation_run_dir=str(run), operation_policy_weights=str(weights),
               operation_position_ranker='native' if fault == 'native' else 'learned', **options)
    assert not run.exists()


def test_independent_pick_refuses_model_selection():
    with pytest.raises(ValueError, match='requires joint_operation'):
        expand('pick', operation_position_ranker='learned')
