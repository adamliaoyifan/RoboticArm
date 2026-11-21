#!/usr/bin/env python3
"""Compare foreground against archived planning priors, never simulator truth."""
import hashlib
import json
from pathlib import Path

import numpy as np
from moveit_msgs.srv import GetPlanningScene
from rclpy.serialization import deserialize_message
from shape_msgs.msg import SolidPrimitive

from analyze_observed_rays import controls, intervals
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN / 'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def pose_matrix(pose):
    result = np.eye(4)
    q, p = pose.orientation, pose.position
    result[:3, :3] = rotation((q.x, q.y, q.z, q.w))
    result[:3, 3] = (p.x, p.y, p.z)
    return result


def main():
    analytic = controls()
    source = RUN / 'driver/0041_before_observe_uld_aperture_aim_response.cdr'
    raw = source.read_bytes()
    scene = deserialize_message(raw, GetPlanningScene.Response).scene
    blocker = json.loads((ROOT.parent / 'engineering/release_blockers/summary.json').read_text())
    snapshot = read_object(STORE, blocker['snapshot'])
    v = snapshot['volume']
    centers = np.array([*v['origin_xy'], v['floor_z']]) + (
        np.array(blocker['overlapping_voxels']['unknown']) + .5) * v['resolution']
    axes = rotation(snapshot['world_from_container']['quaternion_xyzw'])
    centers_world = centers @ axes.T + np.array(snapshot['world_from_container']['translation'])
    geometry = json.loads((ROOT / 'foreground_robot_proximity.json').read_text())
    robot = json.loads((ROOT / 'robot_visibility.json').read_text())
    ik = json.loads((ROOT / 'ik_visibility_comparison.json').read_text())
    camera_origins = dict(measured=np.array(robot['origin_world']),
                          intended=np.array(ik['target_position_world']))
    samples = np.array([row['endpoint_world'] for row in geometry['comparisons']])
    results, objects = [], []
    sample_distances = []
    masks = {name: np.zeros(len(centers), dtype=bool) for name in camera_origins}
    for obj in scene.world.collision_objects:
        if obj.id not in ('robot_pedestal', 'pickup_platform'):
            continue
        assert obj.header.frame_id == 'world'
        for i, (primitive, pose) in enumerate(zip(obj.primitives, obj.primitive_poses)):
            assert primitive.type == SolidPrimitive.BOX
            tf = pose_matrix(obj.pose) @ pose_matrix(pose)
            half = np.array(primitive.dimensions)/2
            local = (samples - tf[:3, 3]) @ tf[:3, :3]
            delta = np.abs(local)-half
            # Distance to box boundary, including interior points.
            dist = np.where(np.any(delta>0, axis=1), np.linalg.norm(np.maximum(delta, 0), axis=1),
                            np.min(-delta, axis=1))
            sample_distances.append(dist)
            row = dict(id=obj.id, primitive=i, dimensions=list(primitive.dimensions),
                       world_from_primitive=tf.tolist(), visibility={})
            local_targets = (centers_world-tf[:3, 3]) @ tf[:3, :3]
            for name, origin in camera_origins.items():
                local_origin = (origin-tf[:3, 3]) @ tf[:3, :3]
                hit, first, last = intervals(local_origin, local_targets,
                                             np.vstack((np.eye(3), -np.eye(3))), np.tile(half, 2))
                hit &= (first < last) & (first < 1) & (last > 0)
                masks[name] |= hit
                row['visibility'][name] = dict(blocked_centers=int(hit.sum()),
                    keys=[key for key, value in zip(blocker['overlapping_voxels']['unknown'], hit) if value])
            objects.append(row)
    assert len(objects) == 2
    distance = np.array(sample_distances)
    for i, sample in enumerate(geometry['comparisons']):
        nearest = int(np.argmin(distance[:, i]))
        results.append(dict(point_index=sample['point_index'], endpoint_world=sample['endpoint_world'],
                            nearest_static_prior=objects[nearest]['id'], static_surface_distance_m=float(distance[nearest, i]),
                            nearest_robot_mesh=sample['nearest_robot_mesh'], robot_surface_distance_m=sample['distance_m']))
    robot_mask = np.array([row['first_t'] is not None for row in robot['cells']])
    summary = dict(scope='static planning-prior compatibility and predicted occlusion, no physical-object truth claim',
                   source=str(source), source_sha256=hashlib.sha256(raw).hexdigest(),
                   controls=analytic, total_unknown_voxels=len(centers), objects=objects,
                   sample_comparisons=results,
                   measured_static_blocked_centers=int(masks['measured'].sum()),
                   measured_robot_or_static_blocked_centers=int((masks['measured']|robot_mask).sum()),
                   intended_static_blocked_centers=int(masks['intended'].sum()),
                   native_integrations=0, admission_calls=0)
    (ROOT / 'static_foreground.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({key: value for key, value in summary.items() if key not in ('objects', 'sample_comparisons')}))
    print(json.dumps([dict(id=row['id'],counts={name:d['blocked_centers'] for name,d in row['visibility'].items()}) for row in objects]))


if __name__ == '__main__':
    main()
