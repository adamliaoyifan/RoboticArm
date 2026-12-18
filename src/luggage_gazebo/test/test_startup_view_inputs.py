"""Real snapshot assembly and named identity refusals for optional view inputs."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from moveit_msgs.msg import PlanningScene, CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config, container_inner_geometry_descriptor)
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_sim_runtime.operation_initialization import InitializationContext
from luggage_sim_runtime.startup_view_inputs import StartupViewInputs, UnsupportedPrediction
from test_joint_operation_observer import columns_for, identity
from test_startup_observation import camera_info


def input_fixture(tmp_path):
    config = load_scene_tf_config(Path(__file__).parents[2]/'luggage_description/config/scene_tf_deploy_update.yaml')
    config['container']['inner'] = dict(length=.2,width=.2,floor_z=.53,ceiling_z=.73,frame_id='container_link')
    scene_path = tmp_path/'scene.yaml'
    scene_path.write_text(yaml.safe_dump(config))
    descriptor = container_inner_geometry_descriptor(config)
    canonical = json.dumps(descriptor,sort_keys=True,separators=(',',':'))
    geometry_path, observer_path = tmp_path/'geometry.yaml', tmp_path/'observer.yaml'
    geometry_path.write_text(yaml.safe_dump(dict(schema='uld_geometry_export_v1', descriptor_json=canonical,
        descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest())))
    observer_path.write_text(yaml.safe_dump(dict(resolution_m=.1,depth_z_min_m=.01,depth_z_max_m=6.,clock_domain='ros')))
    observer = ObserverConfiguration.load(geometry_path,observer_path)
    states = [0]*int(np.prod(observer.dimensions_xyz))
    # Known free and occupied values must never earn information-gain credit.
    states[0], states[1] = 1, 2
    snapshot = assemble_snapshot(observer, identity(observer), 2, columns_for(observer,states), states,
        scene_revision='scene', request_id='view-test')
    model = NS(camera_path=['camera'], model_sha256='model',
        robot=NS(path_to=lambda name:['lidar'], root=ET.fromstring('<robot/>')))
    launch = dict(scene_revision='scene',map_owner=dict(geometry_file=str(geometry_path),config_file=str(observer_path)),
        resolved=dict(scene_tf_config=str(scene_path)))
    info = camera_info()
    info.header.frame_id = 'camera_depth_optical_frame'
    return launch, InitializationContext(1,snapshot), PlanningScene(), model, info


def test_only_active_unknown_keys_are_scored_and_object_pose_is_composed(tmp_path):
    launch,context,scene,model,info = input_fixture(tmp_path)
    obj = CollisionObject(id='public-box')
    obj.header.frame_id = 'world'
    obj.pose.orientation.w = 1.
    obj.pose.position.x = 7.
    local = Pose()
    local.orientation.w = 1.
    local.position.y = 3.
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[1.,2.,3.])]
    obj.primitive_poses = [local]
    scene.world.collision_objects = [obj]
    inputs = StartupViewInputs(launch,context,scene,model,info,lambda:None)
    assert [0,0,0] not in inputs.keys.tolist() and [1,0,0] not in inputs.keys.tolist()
    assert len(inputs.keys) <= 1200
    assert inputs.boxes[0][0][:3,3].tolist() == [7.,3.,0.]
    assert inputs.record['prediction_only'] is True


@pytest.mark.parametrize('sensors,expected', [
    (('rgbd',),[True,False]), (('lidar',),[False,True]), (('rgbd','lidar'),[True,True])])
def test_prediction_uses_only_enabled_sensor_origins(tmp_path,monkeypatch,sensors,expected):
    import luggage_planning.geometry.observation_view_inputs as implementation
    launch,context,scene,model,info=input_fixture(tmp_path)
    model.robot.tcp=lambda joints,path:np.eye(4)
    inputs=StartupViewInputs(launch,context,scene,model,info,lambda:None,enabled_sensors=sensors)
    # Analytic rays: forward optical Z and horizontal lidar X, with no
    # occluders. Only aperture clipping is isolated out for this FOV control.
    inputs.targets=np.array([[0.,0.,1.],[1.,0.,0.]])
    monkeypatch.setattr(implementation,'through_aperture',lambda eye,points,*a:np.ones(len(points),dtype=bool))
    assert inputs.visibility([0.]*6).tolist()==expected
    assert inputs.record['enabled_sensors']==list(sensors)


@pytest.mark.parametrize('damage', ['epoch','scene','geometry','config','truncated','nan_origin','scene_geometry'])
def test_identity_and_incomplete_geometry_refuse_before_prediction(tmp_path, damage):
    launch,context,scene,model,info = input_fixture(tmp_path)
    if damage == 'epoch':
        context = replace(context,epoch=2)
    elif damage == 'scene':
        launch['scene_revision'] = 'other'
    elif damage == 'geometry':
        launch['map_owner']['geometry_file'] = str(tmp_path/'other.yaml')
        Path(launch['map_owner']['geometry_file']).write_text('broken: true\n')
    elif damage == 'config':
        path = Path(launch['map_owner']['config_file'])
        path.write_text(path.read_text().replace('6.0','7.0'))
    elif damage == 'scene_geometry':
        path = Path(launch['resolved']['scene_tf_config'])
        data = yaml.safe_load(path.read_text())
        data['container']['inner']['length'] = .4
        path.write_text(yaml.safe_dump(data))
    else:
        volume = context.snapshot.volume
        volume = replace(volume, **({'states':volume.states[:-1]} if damage=='truncated'
            else {'origin_container':(float('nan'),0.,.53)}))
        context = replace(context,snapshot=replace(context.snapshot,volume=volume))
    # Missing descriptor schema is malformed input, not an optional-model fallback.
    with pytest.raises((ValueError,KeyError)):
        StartupViewInputs(launch,context,scene,model,info,lambda:None)


def test_outside_hull_state_three_is_not_unknown(tmp_path):
    launch,context,scene,model,info = input_fixture(tmp_path)
    volume = context.snapshot.volume
    states = bytearray(volume.states)
    states[2] = 3
    active = list(volume.active)
    active[2] = False
    context = replace(context,snapshot=replace(context.snapshot,
        volume=replace(volume,states=bytes(states),active=tuple(active))))
    inputs = StartupViewInputs(launch,context,scene,model,info,lambda:None)
    assert [0,1,0] not in inputs.keys.tolist()


def test_nonfinite_public_geometry_is_not_an_unsupported_fallback(tmp_path):
    launch,context,scene,model,info = input_fixture(tmp_path)
    obj = CollisionObject(id='public-box')
    obj.header.frame_id = 'world'
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[1.,float('nan'),3.])]
    obj.primitive_poses = [Pose()]
    scene.world.collision_objects = [obj]
    with pytest.raises(ValueError,match='INVALID_SCENE_BOX'):
        StartupViewInputs(launch,context,scene,model,info,lambda:None)


def test_camera_frame_must_match_the_model_optical_frame(tmp_path):
    launch,context,scene,model,info = input_fixture(tmp_path)
    info.header.frame_id = 'other_camera'
    with pytest.raises(ValueError,match='INVALID_INTRINSICS'):
        StartupViewInputs(launch,context,scene,model,info,lambda:None)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_distortion_is_corruption_not_an_optional_model(tmp_path, value):
    launch, context, scene, model, info = input_fixture(tmp_path)
    info.d = [value]
    with pytest.raises(ValueError, match='STARTUP_VIEW_INVALID_INTRINSICS') as caught:
        StartupViewInputs(launch, context, scene, model, info, lambda: None)
    assert not isinstance(caught.value, UnsupportedPrediction)


@pytest.mark.parametrize('distortion', [[], [0.] * 5])
def test_empty_and_zero_distortion_keep_the_pinhole_prediction(tmp_path, distortion):
    launch, context, scene, model, info = input_fixture(tmp_path)
    info.d = distortion
    inputs = StartupViewInputs(launch, context, scene, model, info, lambda: None)
    assert inputs.record['prediction_only'] is True
