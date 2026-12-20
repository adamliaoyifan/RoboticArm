"""Exercise both ROS consumers with a real observer configuration and no motion."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
from rclpy.context import Context
from rclpy.node import Node
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_mapping.configuration import owner_configuration
from luggage_packing.continuous_support import CONTINUOUS, NATIVE, support_settings
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.joint_operation.vertical_policy import default_policy_path, load_policy


@pytest.fixture(scope='module')
def model():
    share = Path(get_package_share_directory('luggage_description'))
    scene = share/'config/scene_tf_deploy_update.yaml'
    xml, _ = expand_and_patch(share/'urdf/elfin_s20_with_camera.urdf.xacro', config_path=scene,
                              xacro_args=['use_gz_sim:=true'])
    semantic = (share/'config/S20_with_camera.srdf').read_text()
    translation, rpy = world_transform(load_scene_tf_config(scene), 'container_link')
    return dict(scene_tf_config=str(scene), container_translation=list(translation),
                container_quaternion_xyzw=Rotation.from_euler('xyz', rpy).as_quat().tolist(),
                robot_description=xml,
                robot_description_semantic=semantic.replace('name="elfin_s20_with_camera"', 'name="S20"', 1))


@pytest.fixture(params=['prepare', 'execute'])
def consumer(request, tmp_path, monkeypatch, model):
    monkeypatch.setenv('ELFIN_SUPPORT_POLICY', 'invalid')
    monkeypatch.setenv('ELFIN_SUPPORT_THRESHOLDS', 'invalid')
    context = Context()
    context.init(args=[])
    policy = load_policy()

    def create(*, elevation=True, **overrides):
        owner = owner_configuration(backend='observer', scene=model['scene_tf_config'], artifact_root=tmp_path,
            observer_config=Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml',
            elevation_stats=dict(enabled=elevation), resolution_override='.02')
        values = dict(model, use_sim_time=True, map_backend='observer', frame_scene_revision='scene',
            observer_geometry_file=owner.geometry_file, observer_config_file=owner.observer_config_file,
            canonical_phase_geometry=True, collision_margin_m=policy.collision.collision_margin_m,
            vertical_collision_margin_m=policy.collision.vertical_collision_margin_m,
            vertical_policy_file=str(default_policy_path()), vertical_policy_digest=policy.digest,
            support_policy=CONTINUOUS, min_support_ratio=.8)
        if request.param == 'prepare':
            values.update(search_mode='canonical', simulation_cpp_decision=True,
                          evidence_dir=str(tmp_path/'prepare'), successful_path_cache_directory='')
        values.update(overrides)
        params = [Parameter(key, value=value) for key, value in values.items()]
        if request.param == 'prepare':
            node = JointOperationPrepareNode(context=context, parameter_overrides=params)
            request.addfinalizer(node.destroy_node)
            return node, node
        node = Node('motion_planner', context=context, parameter_overrides=params)
        request.addfinalizer(node.destroy_node)
        return node, OperationRuntimePorts(node, record=lambda *args: None)

    request.addfinalizer(context.try_shutdown)
    return create


@pytest.mark.parametrize('policy,overrides', [
    (NATIVE, {}), (CONTINUOUS, {}), (CONTINUOUS, {'max_plane_rms_m': .002})])
def test_read_only_parameters_ignore_environment(consumer, policy, overrides):
    node, ports = consumer(support_policy=policy, elevation=policy == CONTINUOUS,
                           support_thresholds_json=json.dumps(overrides) if overrides else '')
    for name in ('support_policy', 'support_thresholds_json'):
        assert node.describe_parameter(name).read_only
    assert ports.min_support_ratio == .8
    assert ports.support_settings == support_settings(policy, overrides)
    if isinstance(node, JointOperationPrepareNode):
        assert node.cpp_decision.support_settings == ports.support_settings


def test_empty_parameters_retain_legacy_fallback(consumer, monkeypatch):
    monkeypatch.setenv('ELFIN_SUPPORT_POLICY', CONTINUOUS)
    monkeypatch.setenv('ELFIN_SUPPORT_THRESHOLDS', '{"max_plane_rms_m":0.002}')
    _, ports = consumer(support_policy='')
    assert ports.support_settings == support_settings(CONTINUOUS, dict(max_plane_rms_m=.002))


@pytest.mark.parametrize('overrides,reason', [
    (dict(use_sim_time=False), 'SIMULATION_ONLY'),
    (dict(map_backend='grid_g'), 'REQUIRES_OBSERVER'),
    (dict(elevation=False), 'REQUIRES_ELEVATION_STATS'),
    (dict(support_policy='', support_thresholds_json='{}'), 'INVALID_SUPPORT_POLICY'),
    (dict(support_policy=NATIVE, support_thresholds_json='{}'), 'INVALID_SUPPORT_THRESHOLDS'),
    (dict(support_thresholds_json='[]'), 'INVALID_SUPPORT_THRESHOLDS'),
    (dict(support_thresholds_json='{"unknown":0}'), 'INVALID_SUPPORT_THRESHOLDS'),
])
def test_mixed_capabilities_refused(consumer, overrides, reason):
    with pytest.raises(ValueError, match=reason):
        consumer(**overrides)


@pytest.mark.parametrize('consumer', ['prepare'], indirect=True)
def test_continuous_support_needs_cpp_prepare(consumer):
    with pytest.raises(ValueError, match='REQUIRES_CPP_DECISION'):
        consumer(simulation_cpp_decision=False)
