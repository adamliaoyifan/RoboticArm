#!/usr/bin/env python3
"""Compare measured foreground endpoints with identity-bound robot geometry.

This is a static geometry comparison, not permission to clear any map cell.
Only the robot's own collision model is read; container meshes and GT are not.
"""
import hashlib
import json
from pathlib import Path
import sqlite3
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from ament_index_python.packages import get_package_share_directory
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
from scipy.spatial.transform import Rotation

from analyze_observed_rays import intervals
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN / 'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def transform_matrix(transform):
    t, q = transform.transform.translation, transform.transform.rotation
    result = np.eye(4)
    result[:3, :3] = rotation((q.x, q.y, q.z, q.w))
    result[:3, 3] = (t.x, t.y, t.z)
    return result


def closest(mesh, points):
    return trimesh.proximity.closest_point_naive(mesh, points)


def main():
    control = trimesh.Trimesh(vertices=[[0, 0, 0], [2, 0, 0], [0, 2, 0]],
                              faces=[[0, 1, 2]], process=False)
    projected, distances, _ = closest(control, np.array([[.25, .25, 3.], [2., 2., 0.]]))
    np.testing.assert_allclose(projected, [[.25, .25, 0.], [1., 1., 0.]], atol=1e-12)
    np.testing.assert_allclose(distances, [3., np.sqrt(2)], atol=1e-12)

    foreground = json.loads((ROOT / 'foreground_and_mask.json').read_text())
    stamp = foreground['stamp_ns']
    source = foreground['unmasked_source']
    with sqlite3.connect(Path(source['bag']).resolve().as_uri() + '?mode=ro', uri=True) as db:
        raw = db.execute('select data from messages where id=?', (source['message_row'],)).fetchone()[0]
    assert hashlib.sha256(raw).hexdigest() == source['cdr_sha256']
    cloud = deserialize_message(raw, PointCloud2)
    values = point_cloud2.read_points(cloud, field_names=['x', 'y', 'z'], skip_nans=False)
    points = np.column_stack([values[name] for name in ('x', 'y', 'z')]).astype(float)

    buffer, seen = Buffer(cache_time=Duration(seconds=1000)), set()
    for path in sorted((RUN / 'sensor_window').glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True) as db:
            topics = list(db.execute("select id,name from topics where name in ('/tf','/tf_static')"))
            for topic_id, name in topics:
                for (cdr,) in db.execute('select data from messages where topic_id=?', (topic_id,)):
                    digest = hashlib.sha256(cdr).hexdigest()
                    if digest in seen:
                        continue
                    seen.add(digest)
                    for transform in deserialize_message(cdr, TFMessage).transforms:
                        if name == '/tf_static':
                            buffer.set_transform_static(transform, 'archived-measured-tf')
                        else:
                            buffer.set_transform(transform, 'archived-measured-tf')
    when = Time(nanoseconds=stamp)
    world_from_camera = transform_matrix(buffer.lookup_transform('world', cloud.header.frame_id, when))
    endpoints_world = points @ world_from_camera[:3, :3].T + world_from_camera[:3, 3]
    blocker = json.loads((ROOT.parent / 'engineering/release_blockers/summary.json').read_text())
    snapshot = read_object(STORE, blocker['snapshot'])
    v = snapshot['volume']
    c_axes = rotation(snapshot['world_from_container']['quaternion_xyzw'])
    c_origin = np.array(snapshot['world_from_container']['translation'])
    origin = (world_from_camera[:3, 3] - c_origin) @ c_axes
    endpoints = (endpoints_world - c_origin) @ c_axes
    r_axes, center = np.array(blocker['release_axes_container']), np.array(blocker['release_centre_container'])
    normals = np.vstack((r_axes.T, -r_axes.T))
    limits = np.tile(np.array(blocker['conservative_dimensions_wdh']) / 2, 2) + normals @ center
    valid, r_entry, r_exit = intervals(origin, endpoints, normals, limits, max_parameter=np.inf)
    selected = np.flatnonzero(valid)
    endpoints = endpoints[selected]
    foreground_points = np.zeros(len(selected), dtype=bool)
    grid_origin = np.array([*v['origin_xy'], v['floor_z']])
    for key in blocker['overlapping_voxels']['unknown']:
        low, high = grid_origin + np.array(key) * v['resolution'], grid_origin + (np.array(key) + 1) * v['resolution']
        valid, entry, exit = intervals(origin, endpoints, np.vstack((np.eye(3), -np.eye(3))),
                                       np.r_[high, -low], max_parameter=np.inf)
        foreground_points |= valid & (np.maximum(entry, r_entry[selected]) > 1) & (
            np.maximum(entry, r_entry[selected]) < np.minimum(exit, r_exit[selected]))
    indices = selected[foreground_points]
    # Deterministic sample over the actual unique foreground point indices;
    # no claim about the unsampled endpoints or all historical frames.
    sample = indices[np.unique(np.linspace(0, len(indices)-1, min(32, len(indices))).astype(int))]
    measured = endpoints_world[sample]

    frozen = json.loads((RUN.parent.parent / 'evaluator_contract.json').read_text())['frozen_files']
    urdf_path = RUN / 'runtime/robot.urdf'
    model = ET.fromstring(urdf_path.read_text())
    meshes, comparisons = [], []
    for link in model.findall('link'):
        for collision_i, collision in enumerate(link.findall('collision')):
            geometry = collision.find('geometry')
            mesh_element = geometry.find('mesh')
            if mesh_element is None:
                # The endpoint sample is away from the camera/lidar boxes;
                # omit primitives explicitly rather than pretend complete robot attribution.
                continue
            uri = mesh_element.attrib['filename']
            package, relative = uri[len('package://'):].split('/', 1)
            mesh_path = Path(get_package_share_directory(package)) / relative
            mesh_bytes = mesh_path.read_bytes()
            digest = hashlib.sha256(mesh_bytes).hexdigest()
            assert frozen[str(mesh_path)] == digest, 'ROBOT_MESH_IDENTITY_CHANGED'
            mesh = trimesh.load(mesh_path, force='mesh', process=False)
            mesh.vertices *= np.array([float(x) for x in mesh_element.get('scale', '1 1 1').split()])
            origin_element = collision.find('origin')
            local = np.eye(4)
            if origin_element is not None:
                local[:3, 3] = [float(x) for x in origin_element.get('xyz', '0 0 0').split()]
                local[:3, :3] = Rotation.from_euler('xyz', [float(x) for x in origin_element.get('rpy', '0 0 0').split()]).as_matrix()
            link_tf = transform_matrix(buffer.lookup_transform('world', link.attrib['name'], when))
            world_from_mesh = link_tf @ local
            local_points = (measured - world_from_mesh[:3, 3]) @ world_from_mesh[:3, :3]
            nearest, distance, triangles = closest(mesh, local_points)
            meshes.append(dict(link=link.attrib['name'], collision=collision_i, uri=uri,
                               path=str(mesh_path), sha256=digest, triangles=len(mesh.faces),
                               world_from_mesh=world_from_mesh.tolist()))
            comparisons.append((distance, nearest @ world_from_mesh[:3, :3].T + world_from_mesh[:3, 3], triangles))
    all_distances = np.array([row[0] for row in comparisons])
    results = []
    for i, index in enumerate(sample):
        best = int(np.argmin(all_distances[:, i]))
        results.append(dict(point_index=int(index), endpoint_world=measured[i].tolist(),
                            nearest_robot_mesh=meshes[best]['link'], collision=meshes[best]['collision'],
                            distance_m=float(comparisons[best][0][i]),
                            nearest_point_world=comparisons[best][1][i].tolist(),
                            triangle_index=int(comparisons[best][2][i])))
    summary = dict(scope='static sampled endpoint/identity-bound robot collision-mesh proximity; not material or unique object attribution',
                   stamp_ns=stamp, source=source, urdf_sha256=hashlib.sha256(urdf_path.read_bytes()).hexdigest(),
                   analytic_controls=2, unique_foreground_points=len(indices), sample_points=len(sample),
                   meshes=meshes, comparisons=results, omitted_primitives=['mid360_mount_frame', 'camera_link'],
                   native_integrations=0, admission_calls=0)
    (ROOT / 'foreground_robot_proximity.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({key: value for key, value in summary.items() if key not in ('meshes', 'comparisons')}))
    print(json.dumps(results[:4]))


if __name__ == '__main__':
    main()
