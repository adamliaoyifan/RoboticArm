#!/usr/bin/env python3
"""Four frozen balanced-aim intents against own/public geometry.

This script produces predictions only. It neither samples simulator state nor
updates a map, makes a native request or commands a robot.
"""
import hashlib
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from moveit_msgs.srv import GetPositionIK, GetPlanningScene
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
import trimesh

from luggage_description.scene_tf_config_utils import (
    load_scene_tf_config, world_transform,
    container_opening_aperture_corners_in_container, container_opening_axes_in_container)
from luggage_gazebo.startup_joint_target import StartupViewJointModel
from luggage_gazebo.startup_observation import aperture_camera_pose
from luggage_packing.placement_geometry import rotation
from luggage_planning.geometry.container_aim_utils import look_at_quaternion
from luggage_planning.joint_operation.admission_replay import read_object
from luggage_planning.motion.offline_ik import JOINTS

ROOT = Path(__file__).resolve().parent
PREVIOUS = ROOT.parent/'observation_followup'
sys.path.insert(0, str(PREVIOUS))
from analyze_observed_rays import controls as segment_controls, intervals
from trace_robot_visibility import controls as mesh_controls, segment_mesh_first_parameter
from trace_static_foreground import pose_matrix

RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN/'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def pose_values(pose):
    p, q = pose.position, pose.orientation
    return np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])


def projected(eye, quat, targets, info):
    local = (targets-eye) @ rotation(quat)
    z = local[:, 2]
    u = np.divide(info.k[0]*local[:, 0], z, out=np.full(len(z), np.inf), where=z>0)+info.k[2]
    v = np.divide(info.k[4]*local[:, 1], z, out=np.full(len(z), np.inf), where=z>0)+info.k[5]
    in_image = (z>0)&(u>=0)&(u<=info.width-1)&(v>=0)&(v<=info.height-1)
    return np.column_stack((u, v, z)), in_image


def fit_intent(offset, center, outward, up, corners, info, initial_distance):
    def evaluate(distance):
        eye = center+offset+outward*distance
        quat = np.array(look_at_quaternion(eye, center, up=up.tolist()))
        image, inside = projected(eye, quat, corners, info)
        return bool(np.all(inside)), eye, quat, image
    low, high = 0., initial_distance
    for _ in range(32):
        if evaluate(high)[0]:
            break
        high *= 2
    else:
        raise ValueError('STANDOFF_NOT_FOUND_IN_DECLARED_EXPANSION')
    for _ in range(60):
        middle = (low+high)/2
        if evaluate(middle)[0]:
            high = middle
        else:
            low = middle
    valid, eye, quat, image = evaluate(high)
    assert valid
    return eye, quat, high, image


def main():
    began = time.monotonic()
    analytic = dict(segments=segment_controls(), meshes=mesh_controls())
    info_path = RUN/'driver/0036_startup_view_camera_info.cdr'
    request_path = RUN/'driver/0037_startup_view_ik_request.cdr'
    scene_path = RUN/'driver/0041_before_observe_uld_aperture_aim_response.cdr'
    info = deserialize_message(info_path.read_bytes(), CameraInfo)
    request = deserialize_message(request_path.read_bytes(), GetPositionIK.Request).ik_request
    scene = deserialize_message(scene_path.read_bytes(), GetPlanningScene.Response).scene
    launch_path = RUN/'runtime/launch.json'
    launch = json.loads(launch_path.read_text())
    scene_config_path = Path(launch['resolved']['scene_tf_config'])
    frozen = json.loads((RUN.parent.parent/'evaluator_contract.json').read_text())['frozen_files']
    assert sha(scene_config_path) == frozen[str(scene_config_path)]
    assert info.header.frame_id == request.ik_link_name == 'camera_depth_optical_frame'
    assert request.pose_stamped.header.frame_id == 'world'
    assert not np.any(info.d) and info.k[0]>0 and info.k[4]>0
    xml_path, semantic_path = RUN/'runtime/robot.urdf', RUN/'runtime/robot.srdf'
    model = StartupViewJointModel(xml_path.read_text(), semantic_path.read_text(), launch['model_sha256'])
    source_paths = [info_path, request_path, scene_path, launch_path, scene_config_path, xml_path, semantic_path,
                    Path('src/luggage_gazebo/luggage_gazebo/startup_observation.py'),
                    Path('src/luggage_gazebo/luggage_gazebo/startup_joint_target.py'),
                    PREVIOUS/'trace_robot_visibility.py', PREVIOUS/'analyze_observed_rays.py',
                    PREVIOUS/'trace_static_foreground.py', PREVIOUS/'foreground_robot_proximity.json',
                    PREVIOUS/'manifest.sha256', RUN.parent.parent/'evaluator_contract.json',
                    ROOT.parent/'engineering/release_blockers/summary.json']

    expected_position, expected_quat = pose_values(request.pose_stamped.pose)
    original = aperture_camera_pose(launch, info)
    original_position, original_quat = pose_values(original.pose)
    baseline_position_error = float(np.linalg.norm(original_position-expected_position))
    baseline_rotation_error = float((Rotation.from_quat(original_quat).inv()*Rotation.from_quat(expected_quat)).magnitude())
    assert baseline_position_error <= 1e-9 and baseline_rotation_error <= 1e-9
    config = load_scene_tf_config(scene_config_path)
    xyz, rpy = world_transform(config, 'container_link')
    c_rotation = Rotation.from_euler('xyz', rpy)
    corners = c_rotation.apply(container_opening_aperture_corners_in_container(config))+xyz
    center = corners.mean(axis=0)
    normal, lateral, vertical = [c_rotation.apply(value) for value in container_opening_axes_in_container(config)]
    width = float(np.ptp((corners-center)@lateral))
    height = float(np.ptp((corners-center)@vertical))
    initial_distance = float((original_position-center)@normal)
    matrix = [('half_plus_center_aim', lateral*width/4, .5, 0.),
              ('half_plus_eighth_down', lateral*width/4, .5, .125),
              ('half_center_center_aim', np.zeros(3), .5, 0.),
              ('half_center_eighth_down', np.zeros(3), .5, .125)]
    baseline_path = ROOT.parent/'viewpoint_followup/camera_origins.json'
    baseline_bundle = json.loads(baseline_path.read_text())
    baseline = next(row for row in baseline_bundle['cells'] if row['case'] == 'baseline')
    assert baseline_bundle['complete'] and baseline['predicted_visible_floor'] == 125
    source_paths.extend([baseline_path, ROOT.parent/'viewpoint_followup/compare_camera_origins.py',
                         Path('docs/plans/PACKING_BALANCED_VIEW_DIAGNOSIS_20261122.md')])

    blocker = json.loads((ROOT.parent/'engineering/release_blockers/summary.json').read_text())
    snapshot = read_object(STORE, blocker['snapshot'])
    v = snapshot['volume']
    active = np.asarray(v['active'], dtype=np.uint8).reshape(v['nz'],v['ny'],v['nx'])
    floor_keys = [[x, y, 0] for y in range(0, v['ny'], 5) for x in range(0, v['nx'], 5) if active[0,y,x]]
    witness_keys = blocker['overlapping_voxels']['unknown']
    keys = np.array(floor_keys+witness_keys)
    centers = np.array([*v['origin_xy'], v['floor_z']])+(keys+.5)*v['resolution']
    c_axes = rotation(snapshot['world_from_container']['quaternion_xyzw'])
    targets = centers@c_axes.T+np.array(snapshot['world_from_container']['translation'])
    floor_count = len(floor_keys)
    primitives = []
    for obj in scene.world.collision_objects:
        if obj.id not in ('robot_pedestal', 'pickup_platform'):
            continue
        assert obj.header.frame_id == 'world'
        for primitive, pose in zip(obj.primitives, obj.primitive_poses):
            assert primitive.type == SolidPrimitive.BOX
            primitives.append((obj.id, pose_matrix(obj.pose)@pose_matrix(pose), np.array(primitive.dimensions)/2))
    assert len(primitives) == 2
    own_geometry = json.loads((PREVIOUS/'foreground_robot_proximity.json').read_text())
    meshes = []
    for entry in own_geometry['meshes']:
        path = Path(entry['path'])
        assert sha(path) == entry['sha256'] == frozen[str(path)]
        mesh = trimesh.load(path, force='mesh', process=False)
        collision = model.robot.root.find("link[@name='%s']" % entry['link']).findall('collision')[entry['collision']]
        element = collision.find('geometry/mesh')
        mesh.vertices *= np.array([float(x) for x in element.get('scale','1 1 1').split()])
        origin = collision.find('origin')
        tf = np.eye(4)
        if origin is not None:
            tf[:3, 3] = [float(x) for x in origin.get('xyz','0 0 0').split()]
            tf[:3, :3] = Rotation.from_euler('xyz',[float(x) for x in origin.get('rpy','0 0 0').split()]).as_matrix()
        meshes.append((entry, model.robot.path_to(entry['link']), mesh.triangles.copy(), tf))
    parameters_path = RUN/'runtime/map_owner/5918f8905a3bb8e6c981a0cce87cb4b26f02c0bc2c2d8997bf3facfb5718b67c/observer.yaml'
    import yaml
    parameters = yaml.safe_load(parameters_path.read_text())
    result = dict(scope='four partial-opening intents plus sealed baseline; predictions under own meshes and two public static boxes only',
        controls=analytic, inputs={str(path):sha(path) for path in source_paths+[parameters_path]},
        baseline_position_error_m=baseline_position_error, baseline_rotation_error_rad=baseline_rotation_error,
        snapshot=blocker['snapshot'], floor_keys=floor_keys, witness_keys=witness_keys,
        camera_info=dict(width=info.width,height=info.height,k=list(info.k)), aperture_corners_world=corners.tolist(),
        aperture_center_world=center.tolist(), aperture_width=width, aperture_height=height,
        model_sha256=launch['model_sha256'], native_plan_calls=0, map_acquisitions=0, admission_calls=0,
        omitted_robot_primitives=own_geometry['omitted_primitives'], cells=[baseline],
        reused_baseline_sha256=sha(baseline_path), pure_refinements=0, complete=False)
    path = ROOT/'camera_origins.json'
    path.write_text(json.dumps(result,indent=2)+'\n')
    measured = dict(zip(request.robot_state.joint_state.name,request.robot_state.joint_state.position))
    start = np.array([measured[name] for name in JOINTS])
    for order,(label,offset,fraction,aim_fraction) in enumerate(matrix, start=1):
        stage = time.monotonic()
        standoff = initial_distance*fraction
        eye = center+offset+normal*standoff
        aim = center-vertical*height*aim_fraction
        quat = np.asarray(look_at_quaternion(eye, aim, up=vertical.tolist()))
        image, corner_inside = projected(eye, quat, corners, info)
        row = dict(case=label,matrix_order=order,camera_position_world=eye.tolist(),camera_quaternion_xyzw=quat.tolist(),
                   aperture_offset_world=offset.tolist(),outward_standoff=standoff,projected_corners=image.tolist(),
                   aim_world=aim.tolist(), aperture_corners_in_image=corner_inside.astype(int).tolist(),
                   intent_elapsed_s=time.monotonic()-stage)
        stage = time.monotonic()
        refined, detail = model.refine_seed(JOINTS,request.robot_state.joint_state,eye,quat)
        result['pure_refinements'] += 1
        row.update(refinement=detail,refinement_elapsed_s=time.monotonic()-stage,joints=list(refined) if refined is not None else None)
        stage = time.monotonic()
        projection, in_image = projected(eye,quat,targets,info)
        in_range = (projection[:,2]>=parameters['depth_z_min_m'])&(projection[:,2]<=parameters['depth_z_max_m'])
        eligible = in_image&in_range
        blocked = np.zeros(len(targets),dtype=bool)
        row['static_objects'] = []
        for object_id,tf,half in primitives:
            origin = (eye-tf[:3,3])@tf[:3,:3]
            local_targets = (targets-tf[:3,3])@tf[:3,:3]
            hit,entry,exit = intervals(origin,local_targets,np.vstack((np.eye(3),-np.eye(3))),np.tile(half,2))
            hit &= (entry<exit)&(entry<1)&(exit>0)
            blocked |= hit
            row['static_objects'].append(dict(id=object_id,floor_blocked=int(hit[:floor_count].sum()),
                                               witness_blocked=int(hit[floor_count:].sum())))
        row['robot_meshes'] = []
        if refined is not None:
            for entry,link_path,triangles,local in meshes:
                tf = model.robot.tcp(refined,link_path)@local
                world_triangles = triangles@tf[:3,:3].T+tf[:3,3]
                hit = np.isfinite(segment_mesh_first_parameter(eye,targets,world_triangles))
                blocked |= hit
                row['robot_meshes'].append(dict(link=entry['link'],collision=entry['collision'],
                    floor_blocked=int(hit[:floor_count].sum()),witness_blocked=int(hit[floor_count:].sum())))
            visible = eligible&~blocked
            row['predicted_visible_floor'] = int(visible[:floor_count].sum())
            row['predicted_visible_witness'] = int(visible[floor_count:].sum())
            row['floor_visibility_mask'] = visible[:floor_count].astype(int).tolist()
            row['witness_visibility_mask'] = visible[floor_count:].astype(int).tolist()
            row['joint_travel_l1_rad'] = float(np.abs(np.array(refined)-start).sum())
        row.update(floor_in_image_and_range=int(eligible[:floor_count].sum()),
                   witness_in_image_and_range=int(eligible[floor_count:].sum()),
                   visibility_elapsed_s=time.monotonic()-stage)
        result['cells'].append(row)
        path.write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps({key:row[key] for key in ('case','camera_position_world','outward_standoff','floor_in_image_and_range',
              'witness_in_image_and_range','refinement_elapsed_s','visibility_elapsed_s')},
              ),json.dumps({key:row[key] for key in ('predicted_visible_floor','predicted_visible_witness','joint_travel_l1_rad') if key in row}),flush=True)
    result['complete'] = len(result['cells']) == 5
    result['elapsed_s'] = time.monotonic()-began
    ranking = sorted([row for row in result['cells'] if row['case'] != 'baseline' and row['joints'] is not None
                      and row['predicted_visible_floor'] > baseline['predicted_visible_floor']],key=lambda row:(
        -row['predicted_visible_floor'],row['joint_travel_l1_rad'],row['matrix_order']))
    result['native_candidate_order'] = []  # Native ranking requires the paired coupled/unknown gate.
    path.write_text(json.dumps(result,indent=2)+'\n')
    freeze = dict(schema='balanced_camera_matrix_freeze_v1',file=path.name,sha256=sha(path),
                  native_candidate_order=result['native_candidate_order'],maximum_native_calls=2,phase='camera_only_no_native_authorization')
    (ROOT/'matrix_freeze.json').write_text(json.dumps(freeze,indent=2)+'\n')
    print(json.dumps(freeze))


if __name__ == '__main__':
    main()
