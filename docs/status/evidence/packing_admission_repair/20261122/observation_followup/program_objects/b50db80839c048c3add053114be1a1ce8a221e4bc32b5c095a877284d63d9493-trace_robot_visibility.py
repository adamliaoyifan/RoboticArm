#!/usr/bin/env python3
"""Finite-segment robot mesh visibility controls and archived-view diagnosis.

Ray intersections predict occlusion, never free-space measurements or routes.
The model consists only of the robot's identity-bound collision meshes.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh
import xml.etree.ElementTree as ET
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN / 'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def segment_mesh_first_parameter(origin, targets, triangles):
    """First triangle intersection at 0<t<1; +inf means none.

    Moller-Trumbore with double-sided triangles; normalized segment parameter,
    not a metric distance. Coplanar segments have no unique plane crossing.
    Only floating-point degeneracy is treated here, no collision margin.
    """
    edge1 = triangles[:, 1] - triangles[:, 0]
    edge2 = triangles[:, 2] - triangles[:, 0]
    origin_to_v0 = origin - triangles[:, 0]
    q = np.cross(origin_to_v0, edge1)
    numerator = np.einsum('ij,ij->i', edge2, q)
    results = []
    for first in range(0, len(targets), 16):
        direction = targets[first:first+16] - origin
        cross = np.cross(direction[:, None, :], edge2[None, :, :])
        determinant = np.einsum('tj,rtj->rt', edge1, cross)
        parallel = np.abs(determinant) <= np.finfo(float).eps * np.maximum(
            np.linalg.norm(edge1, axis=1)[None, :] * np.linalg.norm(cross, axis=2), 1e-300)
        inverse = np.divide(1., determinant, out=np.zeros_like(determinant), where=~parallel)
        u = np.einsum('tj,rtj->rt', origin_to_v0, cross) * inverse
        v = np.einsum('rj,tj->rt', direction, q) * inverse
        t = numerator[None, :] * inverse
        inside = ~parallel & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0) & (t < 1)
        results.extend(np.min(np.where(inside, t, np.inf), axis=1).tolist())
    return np.array(results)


def controls():
    triangle = np.array([[[0., 0., 1.], [2., 0., 1.], [0., 2., 1.]]])
    origin = np.array([.25, .25, 0.])
    cases = [
        ('crossing', [ .25, .25, 2.], .5),
        ('ends_before', [.25, .25, .5], np.inf),
        ('behind_origin', [.25, .25, -2.], np.inf),
        ('outside_triangle', [8., 8., 2.], np.inf),
        ('parallel', [1., .25, 0.], np.inf),
        ('zero_length', origin, np.inf),
        ('edge_crossing', [-.25, .25, 2.], .5),
    ]
    results = []
    for name, target, expected in cases:
        actual = segment_mesh_first_parameter(origin, np.array([target]), triangle)[0]
        assert (np.isinf(actual) and np.isinf(expected)) or abs(actual-expected) < 1e-12, name
        reverse_winding = segment_mesh_first_parameter(origin, np.array([target]), triangle[:, ::-1])[0]
        assert (np.isinf(actual) and np.isinf(reverse_winding)) or abs(actual-reverse_winding) < 1e-12
        shift = np.array([7., -3., 5.])
        translated = segment_mesh_first_parameter(origin+shift, np.array([target])+shift, triangle+shift)[0]
        assert (np.isinf(actual) and np.isinf(translated)) or abs(actual-translated) < 1e-12
        results.append(dict(name=name, first_t=None if np.isinf(actual) else float(actual),
                            reverse_winding=True, translation=True))
    return results


def main():
    qualified = controls()
    provenance = json.loads((ROOT / 'foreground_robot_proximity.json').read_text())
    blocker = json.loads((ROOT.parent / 'engineering/release_blockers/summary.json').read_text())
    snapshot = read_object(STORE, blocker['snapshot'])
    v = snapshot['volume']
    centers = np.array([*v['origin_xy'], v['floor_z']]) + (
        np.array(blocker['overlapping_voxels']['unknown']) + .5) * v['resolution']
    axes = rotation(snapshot['world_from_container']['quaternion_xyzw'])
    centers_world = centers @ axes.T + np.array(snapshot['world_from_container']['translation'])
    # Camera optical TF from exact source-frame projection, not current scene.
    projection = json.loads((ROOT / 'unknown_camera_projection.json').read_text())
    # Read the same archived URDF camera transform through recorded mesh TFs:
    # no guessed base/world equality and no simulator geometry.
    rows = projection.get('frames', projection.get('results', []))
    assert rows, 'ARCHIVED_CAMERA_TRANSFORM_REQUIRED'
    camera_row = next(row for row in rows if row['stamp_ns'] == provenance['stamp_ns'])
    origin = np.array(camera_row['camera_origin_container']) @ axes.T + np.array(
        snapshot['world_from_container']['translation'])
    per_mesh = []
    all_t = []
    urdf = ET.fromstring((RUN / 'runtime/robot.urdf').read_text())
    for entry in provenance['meshes']:
        path = Path(entry['path'])
        assert hashlib.sha256(path.read_bytes()).hexdigest() == entry['sha256']
        mesh = trimesh.load(path, force='mesh', process=False)
        element = urdf.find("link[@name='%s']" % entry['link']).findall('collision')[entry['collision']].find('geometry/mesh')
        mesh.vertices *= np.array([float(x) for x in element.get('scale', '1 1 1').split()])
        tf = np.array(entry['world_from_mesh'])
        triangles = mesh.triangles @ tf[:3, :3].T + tf[:3, 3]
        t = segment_mesh_first_parameter(origin, centers_world, triangles)
        per_mesh.append(dict(link=entry['link'], collision=entry['collision'],
                             blocked_voxels=int(np.isfinite(t).sum())))
        all_t.append(t)
    values = np.array(all_t)
    best = np.argmin(values, axis=0)
    minimum = values[best, np.arange(len(centers))]
    cells = [dict(index=key, first_t=float(minimum[i]) if np.isfinite(minimum[i]) else None,
                  first_link=per_mesh[int(best[i])]['link'] if np.isfinite(minimum[i]) else None)
             for i, key in enumerate(blocker['overlapping_voxels']['unknown'])]
    summary = dict(scope='unknown voxel-centre visibility through archived own-robot collision meshes; not measured free-space proof',
                   controls=qualified, stamp_ns=provenance['stamp_ns'], origin_world=origin.tolist(),
                   total_voxels=len(cells), robot_occluded_centers=int(np.isfinite(minimum).sum()),
                   per_mesh=per_mesh, cells=cells, omitted_primitives=provenance['omitted_primitives'],
                   native_integrations=0, admission_calls=0)
    (ROOT / 'robot_visibility.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({key: value for key, value in summary.items() if key != 'cells'}))


if __name__ == '__main__':
    main()
