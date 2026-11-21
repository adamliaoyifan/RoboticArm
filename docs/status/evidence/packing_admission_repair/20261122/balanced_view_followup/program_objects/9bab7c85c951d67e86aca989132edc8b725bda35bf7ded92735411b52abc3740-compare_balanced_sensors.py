#!/usr/bin/env python3
"""Five reused joint states; exact ray predictions for both rigidly linked sensors."""
import hashlib
import json
from pathlib import Path
import sqlite3
import sys
import time

import numpy as np
from moveit_msgs.srv import GetPlanningScene
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from shape_msgs.msg import SolidPrimitive
import trimesh
import yaml

from luggage_gazebo.startup_joint_target import StartupViewJointModel
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

ROOT = Path(__file__).resolve().parent
PRIOR = ROOT
OBS = ROOT.parent/'observation_followup'
sys.path.insert(0, str(OBS))
from analyze_observed_rays import intervals
from trace_robot_visibility import segment_mesh_first_parameter, controls
from trace_static_foreground import pose_matrix
sys.path.insert(0, str(ROOT.parent/'viewpoint_followup'))
from compare_camera_origins import projected

RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN/'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def save(name, value):
    (ROOT/name).write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def aabb_candidates(origin, targets, triangles):
    """Closed slab broad phase, outward-rounded; never a safety decision."""
    low = np.nextafter(triangles.min(axis=(0, 1)), -np.inf)
    high = np.nextafter(triangles.max(axis=(0, 1)), np.inf)
    direction = targets-origin
    first = np.zeros(len(targets))
    last = np.ones(len(targets))
    possible = np.ones(len(targets), dtype=bool)
    for axis in range(3):
        speed = direction[:, axis]
        parallel = speed == 0
        possible &= ~parallel | ((origin[axis] >= low[axis]) & (origin[axis] <= high[axis]))
        a = np.divide(low[axis]-origin[axis], speed, out=np.zeros(len(targets)), where=~parallel)
        b = np.divide(high[axis]-origin[axis], speed, out=np.zeros(len(targets)), where=~parallel)
        first = np.maximum(first, np.where(parallel, -np.inf, np.minimum(a, b)))
        last = np.minimum(last, np.where(parallel, np.inf, np.maximum(a, b)))
    return possible & (first <= last) & (last > 0) & (first < 1)


def bounded_intersection(origin, targets, triangles):
    possible = aabb_candidates(origin, targets, triangles)
    result = np.full(len(targets), np.inf)
    if possible.any():
        result[possible] = segment_mesh_first_parameter(origin, targets[possible], triangles)
    return result


def qualify_broad_phase():
    controls()
    triangle = np.array([[[0., 0., 1.], [2., 0., 1.], [0., 2., 1.]]])
    origin = np.array([.25, .25, 0.])
    targets = np.array([[.25, .25, 2.], [.25, .25, .5], [.25, .25, -2.],
                        [8., 8., 2.], [1., .25, 0.], origin, [-.25, .25, 2.]])
    for shift in (np.zeros(3), np.array([7., -3., 5.])):
        for order in (triangle, triangle[:, ::-1]):
            expected = segment_mesh_first_parameter(origin+shift, targets+shift, order+shift)
            actual = bounded_intersection(origin+shift, targets+shift, order+shift)
            assert np.array_equal(actual, expected)
    return dict(analytic_controls=7, reverse_winding=True, translation=True)


def measured_frame_check(spec):
    rows = OBS/'measured_ray_cohorts/clouds.jsonl'
    with rows.open() as stream:
        row = next(json.loads(line) for line in stream
                   if (json.loads(line)['sensor'] == 'livox' and json.loads(line)['before_snapshot']))
    path = Path(row['bag'])
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True) as connection:
        raw = connection.execute('select data from messages where id=?', (row['message_row'],)).fetchone()[0]
    assert hashlib.sha256(raw).hexdigest() == row['cloud_sha256']
    cloud = deserialize_message(raw, PointCloud2)
    assert cloud.header.frame_id == 'livox_frame', 'LIDAR_FRAME_NOT_QUALIFIED'
    points = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=False)
    xyz = np.column_stack([points[name] for name in ('x', 'y', 'z')]).astype(float)
    xyz = xyz[np.all(np.isfinite(xyz), axis=1)]
    elevation = np.rad2deg(np.arctan2(xyz[:, 2], np.linalg.norm(xyz[:, :2], axis=1)))
    low, high = spec['vertical_fov_degrees']
    # Float32 cloud compatibility check, not a sensor accuracy or collision allowance.
    outside = (elevation < low-1e-4) | (elevation > high+1e-4)
    result = dict(source=row, frame=cloud.header.frame_id, finite_points=len(xyz),
                  elevation_min_degrees=float(elevation.min()), elevation_max_degrees=float(elevation.max()),
                  outside_typical_fov=int(outside.sum()), tolerance_degrees=1e-4)
    save('measured_frame_check.json', result)
    assert not outside.any(), 'MEASURED_LIDAR_AXIS_INCOMPATIBLE_WITH_SPEC'
    return result


def main():
    began = time.monotonic()
    analytic = qualify_broad_phase()
    matrix_path = PRIOR/'camera_origins.json'
    freeze = json.loads((PRIOR/'matrix_freeze.json').read_text())
    assert sha(matrix_path) == freeze['sha256']
    matrix = json.loads(matrix_path.read_text())
    assert matrix['complete'] and len(matrix['cells']) == 5
    spec = json.loads((ROOT/'device_spec.json').read_text())
    measured = measured_frame_check(spec)
    launch = json.loads((RUN/'runtime/launch.json').read_text())
    model = StartupViewJointModel((RUN/'runtime/robot.urdf').read_text(),
                                 (RUN/'runtime/robot.srdf').read_text(), launch['model_sha256'])
    scene_path = RUN/'driver/0041_before_observe_uld_aperture_aim_response.cdr'
    scene = deserialize_message(scene_path.read_bytes(), GetPlanningScene.Response).scene
    box_models = []
    for obj in scene.world.collision_objects:
        if obj.id in ('robot_pedestal', 'pickup_platform'):
            assert obj.header.frame_id == 'world'
            for primitive, pose in zip(obj.primitives, obj.primitive_poses):
                assert primitive.type == SolidPrimitive.BOX
                box_models.append((obj.id, pose_matrix(obj.pose)@pose_matrix(pose), np.array(primitive.dimensions)/2))
    assert len(box_models) == 2
    blockers = json.loads((ROOT.parent/'engineering/release_blockers/summary.json').read_text())
    snapshot = read_object(STORE, blockers['snapshot'])
    volume = snapshot['volume']
    active = np.asarray(volume['active']).reshape(volume['nz'], volume['ny'], volume['nx'])
    volume_keys = [[x, y, z] for z in range(0, volume['nz'], 5)
                   for y in range(0, volume['ny'], 5) for x in range(0, volume['nx'], 5) if active[z,y,x]]
    floor_keys, witness_keys = matrix['floor_keys'], matrix['witness_keys']
    domains = {'floor': floor_keys, 'volume': volume_keys, 'witness': witness_keys}
    world_axes = rotation(snapshot['world_from_container']['quaternion_xyzw'])
    world_origin = np.asarray(snapshot['world_from_container']['translation'])
    target_sets = {}
    for name, keys in domains.items():
        assert len(keys) == len({tuple(key) for key in keys})
        centers = np.array([*volume['origin_xy'],volume['floor_z']])+(np.array(keys)+.5)*volume['resolution']
        target_sets[name] = centers@world_axes.T+world_origin
    save('domains.json', dict(snapshot=blockers['snapshot'], keys=domains,
                              world_targets={k:v.tolist() for k,v in target_sets.items()}))
    all_targets = np.vstack(list(target_sets.values()))
    qualification_targets = np.vstack((target_sets['floor'], target_sets['witness']))
    ranges = {}
    start = 0
    for name, values in target_sets.items():
        ranges[name] = slice(start,start+len(values))
        start += len(values)
    mesh_models = []
    geometry_path = OBS/'foreground_robot_proximity.json'
    geometry = json.loads(geometry_path.read_text())
    identities = {str(p):sha(p) for p in [matrix_path, scene_path, ROOT/'device_spec.json', geometry_path,
                  RUN/'runtime/robot.urdf', RUN/'runtime/robot.srdf', ROOT/'domains.json',
                  OBS/'trace_robot_visibility.py', OBS/'analyze_observed_rays.py',
                  Path('docs/plans/PACKING_BALANCED_VIEW_DIAGNOSIS_20261122.md')]}
    for entry in geometry['meshes']:
        path = Path(entry['path'])
        assert sha(path) == entry['sha256']
        identities[str(path)] = sha(path)
        mesh = trimesh.load(path,force='mesh',process=False)
        collision = model.robot.root.find("link[@name='%s']" % entry['link']).findall('collision')[entry['collision']]
        scale = np.array([float(x) for x in collision.find('geometry/mesh').get('scale','1 1 1').split()])
        mesh.vertices *= scale
        origin = collision.find('origin')
        local = np.eye(4)
        if origin is not None:
            local[:3,3] = [float(x) for x in origin.get('xyz','0 0 0').split()]
            local[:3,:3] = Rotation.from_euler('xyz',[float(x) for x in origin.get('rpy','0 0 0').split()]).as_matrix()
        mesh_models.append((entry, model.robot.path_to(entry['link']), mesh.triangles.copy(), local))
    parameters = yaml.safe_load((RUN/'runtime/map_owner/5918f8905a3bb8e6c981a0cce87cb4b26f02c0bc2c2d8997bf3facfb5718b67c/observer.yaml').read_text())
    info = type('Intrinsics', (), dict(width=matrix['camera_info']['width'], height=matrix['camera_info']['height'],
                                     k=matrix['camera_info']['k']))()
    result = dict(controls=analytic, inputs=identities, frame_compatibility=measured,
                  omitted_robot_primitives=geometry['omitted_primitives'], cells=[], complete=False,
                  refinements=0,native_calls=0,actions=0,live_coverage='not_evaluated',
                  not_converged_cases=[c['case'] for c in matrix['cells'] if c['joints'] is None])
    # Qualify all five poses on the declared original693 camera targets first.
    qualification = []
    qualified_meshes = {}
    for cell in matrix['cells']:
        if cell['joints'] is None:
            continue
        eye = np.array(cell['camera_position_world'])
        tf_camera = model.robot.tcp(cell['joints'], model.camera_path)
        assert np.linalg.norm(tf_camera[:3,3]-eye) <= 1e-6
        world_meshes = []
        for entry,path,triangles,local in mesh_models:
            tf = model.robot.tcp(cell['joints'],path)@local
            world_triangles = triangles@tf[:3,:3].T+tf[:3,3]
            old = segment_mesh_first_parameter(eye, qualification_targets, world_triangles)
            new = bounded_intersection(eye, qualification_targets, world_triangles)
            assert np.array_equal(np.isfinite(old),np.isfinite(new)), 'BROAD_PHASE_FALSE_NEGATIVE'
            world_meshes.append((entry,world_triangles))
        qualification.append(dict(case=cell['case'],targets=len(qualification_targets),meshes=len(world_meshes),mask_parity=True))
        save('broad_phase_qualification.json',qualification)
        qualified_meshes[cell['case']] = world_meshes
    # Finish every converged-case qualification before the larger-domain phase.
    for cell in matrix['cells']:
        if cell['joints'] is None:
            continue
        world_meshes = qualified_meshes[cell['case']]
        tf_camera = model.robot.tcp(cell['joints'],model.camera_path)
        row = dict(case=cell['case'],joints=cell['joints'],sensors={},domains={})
        lidar_tf = model.robot.tcp(cell['joints'],model.robot.path_to('livox_frame'))
        for sensor,sensor_tf in [('optical',tf_camera),('livox',lidar_tf)]:
            sensor_began = time.monotonic()
            eye = sensor_tf[:3,3]
            if sensor=='optical':
                image,in_image = projected(eye,Rotation.from_matrix(sensor_tf[:3,:3]).as_quat(),all_targets,info)
                eligible = in_image & (image[:,2]>=parameters['depth_z_min_m']) & (image[:,2]<=parameters['depth_z_max_m'])
            else:
                local = (all_targets-eye)@sensor_tf[:3,:3]
                radial = np.linalg.norm(local,axis=1)
                angle = np.rad2deg(np.arctan2(local[:,2],np.linalg.norm(local[:,:2],axis=1)))
                eligible = (angle>=spec['vertical_fov_degrees'][0]) & (angle<=spec['vertical_fov_degrees'][1])
                eligible &= (radial>=spec['blind_zone_m']) & (radial<=spec['typical_detection_range_at_10_percent_reflectivity_m'])
            blocked = np.zeros(len(all_targets),dtype=bool)
            for object_id,tf,half in box_models:
                origin = (eye-tf[:3,3])@tf[:3,:3]
                local = (all_targets-tf[:3,3])@tf[:3,:3]
                hit,entry,exit = intervals(origin,local,np.vstack((np.eye(3),-np.eye(3))),np.tile(half,2))
                blocked |= hit & (entry<exit)&(entry<1)&(exit>0)
            for entry,triangles in world_meshes:
                blocked |= np.isfinite(bounded_intersection(eye,all_targets,triangles))
            visible = eligible & ~blocked
            row['sensors'][sensor] = dict(position_world=eye.tolist(),rotation_world=sensor_tf[:3,:3].tolist(),
                eligibility_masks={name:eligible[part].astype(int).tolist() for name,part in ranges.items()},
                visibility_masks={name:visible[part].astype(int).tolist() for name,part in ranges.items()},
                elapsed_s=time.monotonic()-sensor_began)
        for name, keys in domains.items():
            camera = np.array(row['sensors']['optical']['visibility_masks'][name],dtype=bool)
            lidar = np.array(row['sensors']['livox']['visibility_masks'][name],dtype=bool)
            row['domains'][name] = dict(count=len(keys),optical=int(camera.sum()),livox=int(lidar.sum()),
                                        union=int((camera|lidar).sum()),union_mask=(camera|lidar).astype(int).tolist())
        result['cells'].append(row)
        save('coupled_views.json',result)
        print(json.dumps(dict(case=row['case'],domains={k:{x:y for x,y in v.items() if x!='union_mask'} for k,v in row['domains'].items()})),flush=True)
    baseline = result['cells'][0]
    assert baseline['case']=='baseline'
    for row in result['cells']:
        for name, data in row['domains'].items():
            old = np.array(baseline['domains'][name]['union_mask'],dtype=bool)
            new = np.array(data['union_mask'],dtype=bool)
            data.update(gained=int((new&~old).sum()),lost=int((old&~new).sum()))
        height = np.array(volume_keys)[:,2]
        old = np.array(baseline['domains']['volume']['union_mask'],dtype=bool)
        new = np.array(row['domains']['volume']['union_mask'],dtype=bool)
        row['per_iz'] = [dict(iz=int(z),count=int((height==z).sum()),
           baseline=int((old&(height==z)).sum()),visible=int((new&(height==z)).sum()),
           gained=int((new&~old&(height==z)).sum()),lost=int((old&~new&(height==z)).sum())) for z in sorted(set(height))]
    result.update(complete=True,elapsed_s=time.monotonic()-began)
    save('coupled_views.json',result)


if __name__=='__main__':
    main()
