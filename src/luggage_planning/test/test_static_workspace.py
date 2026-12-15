"""Configured world geometry reaches sync, admission and runtime unchanged."""
import copy
import importlib.util
from pathlib import Path
import threading
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from moveit_msgs.msg import PlanningScene, CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene

from luggage_planning.motion.static_workspace import (
    required_static_object_ids, static_workspace_boxes,
)
from luggage_planning.motion.planning_scene_client import build_collision_object_v2
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.placement_prior.contracts import Transform
from test_joint_operation_scene_admission import scene_config, fixture_scene_file


def platform_config():
    config = scene_config()
    config['pickup_platform'] = dict(enabled=True, size=[1.2, .8, .6],
        translation=[.4, -.2, .1], rotation_rpy=[.2, -.3, .7])
    return config


def platform_object(config):
    box = static_workspace_boxes(config)[0]
    return build_collision_object_v2(box.object_id, box.centre_world,
        box.quaternion_world_xyzw, box.dimensions)


def test_platform_bottom_frame_composes_rotated_half_height():
    config = platform_config()
    spec, = static_workspace_boxes(config)
    rotation = Rotation.from_euler('xyz', [.2, -.3, .7])
    expected = np.array([.4, -.2, .1])+rotation.apply([0., 0., .3])
    np.testing.assert_allclose(spec.centre_world, expected, rtol=0, atol=1e-9)
    np.testing.assert_allclose(spec.quaternion_world_xyzw, rotation.as_quat(), rtol=0, atol=1e-12)
    assert spec.dimensions == (1.2, .8, .6)
    assert required_static_object_ids(config) == {'fixture_uld', 'pickup_platform'}


def test_disabled_platform_is_not_required():
    config = platform_config()
    config['pickup_platform']['enabled'] = False
    assert static_workspace_boxes(config) == ()
    assert required_static_object_ids(config) == {'fixture_uld'}


@pytest.mark.parametrize('pedestal,platform',[(False,False),(False,True),(True,False),(True,True)])
def test_static_ids_cover_both_configured_boxes(pedestal,platform):
    config=platform_config()
    config['pickup_platform']['enabled']=platform
    config['pedestal']=dict(enabled=pedestal,size=[.6,.8,.4],translation=[.2,.3,.1],rotation_rpy=[.2,.1,.4])
    boxes={box.object_id:box for box in static_workspace_boxes(config)}
    assert ('robot_pedestal' in boxes)==pedestal
    assert ('pickup_platform' in boxes)==platform
    assert required_static_object_ids(config)=={'fixture_uld',*boxes}
    if pedestal:
        expected=np.array([.2,.3,.1])+Rotation.from_euler('xyz',[.2,.1,.4]).apply([0.,0.,.2])
        np.testing.assert_allclose(boxes['robot_pedestal'].centre_world,expected,rtol=0,atol=1e-9)


@pytest.mark.parametrize('field,value', [
    ('size', [1., 0., 1.]), ('size', [1., 1.]), ('size', [1., float('nan'), 1.]),
    ('translation', [1., float('inf'), 1.]), ('rotation_rpy', [0., 0.]),
])
def test_invalid_enabled_geometry_is_rejected(field, value):
    config = platform_config()
    config['pickup_platform'][field] = value
    with pytest.raises(ValueError):
        static_workspace_boxes(config)


@pytest.fixture
def guarded_scene(tmp_path):
    _, mesh, uld = fixture_scene_file(tmp_path)
    config = platform_config()
    scene = PlanningScene()
    scene.world.collision_objects = [uld, platform_object(config),
        build_collision_object_v2('unrelated', (4., 4., 4.), (0., 0., 0., 1.), (.1, .1, .1))]
    guard = StaticWorldAdmission(config, Transform((0., 0., 0.), (0., 0., 0., 1.)),
        mesh_path=str(mesh))
    return SimpleNamespace(scene=scene, guard=guard, config=config, mesh=mesh)


def test_matching_platform_and_moveit_object_pose_normalization(guarded_scene):
    f = guarded_scene
    assert f.guard.admit(f.scene) is f.scene
    obj = f.scene.world.collision_objects[1]
    obj.pose = copy.deepcopy(obj.primitive_poses[0])
    obj.primitive_poses[0].position.x = obj.primitive_poses[0].position.y = obj.primitive_poses[0].position.z = 0.
    obj.primitive_poses[0].orientation.x = obj.primitive_poses[0].orientation.y = obj.primitive_poses[0].orientation.z = 0.
    obj.primitive_poses[0].orientation.w = 1.
    assert f.guard.admit(f.scene) is f.scene
    assert f.scene.world.collision_objects[-1].id == 'unrelated'


@pytest.mark.parametrize('damage', ['missing', 'duplicate', 'size', 'pose', 'frame', 'shape', 'remove'])
def test_required_platform_damage_refuses(guarded_scene, damage):
    f = guarded_scene
    obj = f.scene.world.collision_objects[1]
    if damage == 'missing':
        f.scene.world.collision_objects.pop(1)
    elif damage == 'duplicate':
        f.scene.world.collision_objects.append(copy.deepcopy(obj))
    elif damage == 'size':
        obj.primitives[0].dimensions[0] += .01
    elif damage == 'pose':
        obj.primitive_poses[0].position.x += .01
    elif damage == 'frame':
        obj.header.frame_id = 'container_link'
    elif damage == 'shape':
        obj.primitives[0].type = obj.primitives[0].SPHERE
    else:
        obj.operation = obj.REMOVE
    with pytest.raises(ValueError, match='STATIC_PICKUP_PLATFORM'):
        f.guard.admit(f.scene)


def test_runtime_scene_read_rejects_missing_platform_before_any_effect(guarded_scene):
    f = guarded_scene
    ports = OperationRuntimePorts.__new__(OperationRuntimePorts)
    ports.scene_type, ports.scene_client = GetPlanningScene, object()
    ports.static_world, ports.deadline = f.guard, 1.
    calls = []
    def read(client, request, deadline, label):
        calls.append(label)
        return GetPlanningScene.Response(scene=f.scene)
    ports.rpc = SimpleNamespace(call=read)
    assert ports.scene() == f.scene
    f.scene.world.collision_objects.pop(1)
    with pytest.raises(ValueError, match='STATIC_PICKUP_PLATFORM'):
        ports.scene()
    assert calls == ['current_scene', 'current_scene']


@pytest.fixture
def sync_owner(guarded_scene):
    path = Path(__file__).parents[1]/'scripts/scene_manager_node.py'
    spec = importlib.util.spec_from_file_location('static_workspace_sync_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    f = guarded_scene
    objects = {'unrelated': object(), 'pickup_platform': platform_object(f.config)}
    calls = []
    def apply(diff, timeout):
        calls.append(('apply', diff))
        for obj in diff.world.collision_objects:
            if obj.operation == CollisionObject.REMOVE:
                if obj.id not in objects:
                    return False, 'cannot remove absent object'
                objects.pop(obj.id)
            else:
                objects[obj.id] = obj
        return True, ''
    def read(components, timeout):
        scene = PlanningScene()
        if components & (PlanningSceneComponents.WORLD_OBJECT_NAMES | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY):
            scene.world.collision_objects = [obj for obj in objects.values() if isinstance(obj, CollisionObject)]
        return scene
    values = {'container_collision_mesh': str(f.mesh), 'mesh_max_faces': 0}
    owner = SimpleNamespace(_sync_lock=threading.Lock(), _config=lambda:f.config, _sync_timeout_s=30.,
        get_parameter=lambda name:SimpleNamespace(value=values[name]), _world_frame='world',
        get_logger=lambda:SimpleNamespace(info=lambda message:None),
        _scene=SimpleNamespace(apply_diff=apply, get_scene=read))
    return SimpleNamespace(sync=lambda:module.SceneManagerNode._sync_static(owner),
        owner=owner, fixture=f, objects=objects, calls=calls)


def test_sync_adds_platform_once_retains_other_obstacles_without_acm(sync_owner):
    f = sync_owner
    assert f.sync()[0]
    diff, = [call[1] for call in f.calls if call[0]=='apply']
    assert sum(obj.id=='pickup_platform' for obj in diff.world.collision_objects)==1
    assert 'unrelated' in f.objects and 'robot_pedestal' not in f.objects
    assert not diff.allowed_collision_matrix.entry_names
    assert f.objects['pickup_platform'] == platform_object(f.fixture.config)


def test_sync_removes_disabled_owned_platform(sync_owner):
    f = sync_owner
    f.fixture.config['pickup_platform']['enabled'] = False
    assert f.sync()[0]
    assert 'pickup_platform' not in f.objects and 'unrelated' in f.objects


def test_disabled_platform_already_absent(sync_owner):
    f = sync_owner
    f.fixture.config['pickup_platform']['enabled'] = False
    del f.objects['pickup_platform']
    assert f.sync()[0]
    assert len(f.calls) == 1
    assert all(obj.operation == CollisionObject.ADD for obj in f.calls[0][1].world.collision_objects)


def test_invalid_static_geometry_refuses_before_first_scene_write(sync_owner):
    f = sync_owner
    f.fixture.config['pickup_platform']['size'][2] = -1.
    assert not f.sync()[0]
    assert f.calls == []
