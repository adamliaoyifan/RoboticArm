#!/usr/bin/env python3
"""Eight frozen offline IK cells at one archived camera target, never motion."""
import copy
import hashlib
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
from rclpy.serialization import deserialize_message
from moveit_msgs.srv import GetPositionIK
from scipy.spatial.transform import Rotation
import trimesh

from luggage_planning.motion.offline_ik import JOINTS, Urdf, refine_to_pose
from luggage_planning.joint_operation.admission_replay import read_object
from luggage_packing.placement_geometry import rotation
from trace_robot_visibility import controls, segment_mesh_first_parameter

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN / 'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def named(message):
    assert len(message.name) == len(set(message.name))
    values = dict(zip(message.name, message.position))
    assert set(JOINTS) <= values.keys()
    result = np.array([values[name] for name in JOINTS])
    assert np.all(np.isfinite(result))
    return result


def main():
    qualified = controls()
    req_path = RUN / 'driver/0037_startup_view_ik_request.cdr'
    res_path = RUN / 'driver/0038_startup_view_ik_response.cdr'
    request = deserialize_message(req_path.read_bytes(), GetPositionIK.Request).ik_request
    response = deserialize_message(res_path.read_bytes(), GetPositionIK.Response)
    assert response.error_code.val == 1
    urdf_path = RUN / 'runtime/robot.urdf'
    model = Urdf(urdf_path.read_text())
    path = model.path_to(request.ik_link_name)
    assert request.pose_stamped.header.frame_id == model.root_link == 'world'
    lower, upper = np.array(model.joint_limits()).T
    raw = named(response.solution.joint_state)
    seed = named(request.robot_state.joint_state)
    seeds = [('original_solution', raw), ('request_seed', seed), ('limit_midpoint', (lower+upper)/2)]
    for label, reflected in [('reflect_j2', [1]), ('reflect_j3', [2]),
                             ('reflect_j2_j3', [1, 2]), ('reflect_j5', [4]),
                             ('reflect_j3_j5', [2, 4])]:
        value = raw.copy()
        value[reflected] *= -1
        seeds.append((label, value))
    assert len(seeds) == 8
    target = request.pose_stamped.pose
    target_pos = np.array([target.position.x, target.position.y, target.position.z])
    target_quat = np.array([target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w])
    target_rot = Rotation.from_quat(target_quat)

    blocker = json.loads((ROOT.parent / 'engineering/release_blockers/summary.json').read_text())
    snapshot = read_object(STORE, blocker['snapshot'])
    v = snapshot['volume']
    centers = np.array([*v['origin_xy'], v['floor_z']]) + (
        np.array(blocker['overlapping_voxels']['unknown']) + .5) * v['resolution']
    axes = rotation(snapshot['world_from_container']['quaternion_xyzw'])
    centers_world = centers @ axes.T + np.array(snapshot['world_from_container']['translation'])

    geometry = json.loads((ROOT / 'foreground_robot_proximity.json').read_text())
    mesh_data = []
    for entry in geometry['meshes']:
        file = Path(entry['path'])
        assert hashlib.sha256(file.read_bytes()).hexdigest() == entry['sha256']
        mesh = trimesh.load(file, force='mesh', process=False)
        collision = model.root.find("link[@name='%s']" % entry['link']).findall('collision')[entry['collision']]
        element = collision.find('geometry/mesh')
        mesh.vertices *= np.array([float(x) for x in element.get('scale', '1 1 1').split()])
        local = np.eye(4)
        element = collision.find('origin')
        if element is not None:
            local[:3, 3] = [float(x) for x in element.get('xyz', '0 0 0').split()]
            local[:3, :3] = Rotation.from_euler('xyz', [float(x) for x in element.get('rpy', '0 0 0').split()]).as_matrix()
        mesh_data.append((entry, model.path_to(entry['link']), mesh.triangles.copy(), local))

    result = dict(scope='same archived camera target, eight deterministic pure-IK seeds; route and environmental visibility not evaluated',
                  input_hashes={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in [req_path, res_path, urdf_path, ROOT/'OFFLINE_VIEW_COMPARISON.md']},
                  target_position_world=target_pos.tolist(), target_quaternion_xyzw=target_quat.tolist(),
                  controls=qualified, lower=lower.tolist(), upper=upper.tolist(),
                  position_tolerance_m=1e-6, rotation_tolerance_rad=1e-6,
                  cells=[], native_integrations=0, admission_calls=0,
                  ros_services=0, ros_actions=0, physical_motion=False)
    out = ROOT / 'ik_visibility_comparison.json'
    out.write_text(json.dumps(result, indent=2)+'\n')
    for label, unclipped in seeds:
        initial = np.clip(unclipped, lower, upper)
        began = time.monotonic()
        joints, info = refine_to_pose(model, path, target_pos, target_quat, initial,
                                      pos_tol=1e-6, rot_tol=1e-6)
        row = dict(case=label, original_seed=unclipped.tolist(), seed=initial.tolist(),
                   solver=info, elapsed_ik_s=time.monotonic()-began, joints=joints)
        if joints is not None:
            q = np.array(joints)
            assert np.all(q >= lower) and np.all(q <= upper)
            tf = model.tcp(q, path)
            pos_error = float(np.linalg.norm(tf[:3, 3]-target_pos))
            rot_error = float((Rotation.from_matrix(tf[:3, :3]).inv()*target_rot).magnitude())
            assert pos_error <= 1e-6 and rot_error <= 1e-6
            row.update(actual_position_error_m=pos_error, actual_rotation_error_rad=rot_error,
                       bounded=True, camera_position_world=tf[:3, 3].tolist(), per_mesh=[])
            blocked = np.zeros(len(centers_world), dtype=bool)
            for entry, link_path, triangles, local in mesh_data:
                mesh_tf = model.tcp(q, link_path) @ local
                world_triangles = triangles @ mesh_tf[:3, :3].T + mesh_tf[:3, 3]
                hit = np.isfinite(segment_mesh_first_parameter(tf[:3, 3], centers_world, world_triangles))
                blocked |= hit
                row['per_mesh'].append(dict(link=entry['link'], collision=entry['collision'], occluded_centers=int(hit.sum())))
            row['robot_occluded_centers'] = int(blocked.sum())
            row['occluded_keys'] = [key for key, hit in zip(blocker['overlapping_voxels']['unknown'], blocked) if hit]
            row['physical_delta_from_original_rad'] = float(np.max(np.abs(
                np.arctan2(np.sin(q-raw), np.cos(q-raw)))))
        result['cells'].append(row)
        out.write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps({k: value for k, value in row.items() if k not in ('per_mesh', 'occluded_keys')}), flush=True)
    assert len(result['cells']) == 8
    result['complete'] = True
    out.write_text(json.dumps(result, indent=2)+'\n')


if __name__ == '__main__':
    main()
