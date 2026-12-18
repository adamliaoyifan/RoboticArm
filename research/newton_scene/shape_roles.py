"""Shape ownership for the mesh-only carryon trials. SI units, xyzw."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Shape:
    index: int
    body: int
    instance: str
    source: str
    pose: tuple

    def vertices(self, mesh):
        pts = np.asarray(mesh.vertices).reshape(-1, 3)
        if self.pose == (0., 0., 0., 0., 0., 0., 1.):
            return pts
        offset = np.asarray(self.pose[:3])
        xyz = np.asarray(self.pose[3:6])
        t = 2 * np.cross(xyz, pts)
        return (pts + self.pose[6]*t + np.cross(xyz, t) + offset).astype(np.float32)


def cargo_source(info, body):
    paths = info.get('cargo_paths')
    if paths is None:
        return info['cargo']
    if len(paths) != len(info['instances']):
        raise ValueError('missing per-body mesh')
    return paths[body]


def registry(model, info):
    """Read the finalized model once. Static shapes follow ULD registration order."""
    bodies = model.shape_body.numpy().tolist()
    poses = model.shape_transform.numpy()
    scale = model.shape_scale.numpy()
    n = model.body_count
    instances = info.get('instances', [f'carryon-{i}' for i in range(n)])
    limit = 21 if info.get('case') == 'truth-capacity' else 6
    if (not 1 <= n <= limit or len(instances) != n or len(set(instances)) != n
            or any(not isinstance(x, str) or not x or x == 'uld' for x in instances)):
        raise ValueError('invalid cargo identities')
    if (set(bodies) != {-1, *range(n)} or bodies.count(-1) != len(info['uld'])
            or len(bodies) != len(model.shape_source) or poses.shape != (len(bodies), 7)
            or not np.isfinite(poses).all() or not np.all(scale == 1)
            or not np.allclose(np.linalg.norm(poses[:, 3:], axis=1), 1, atol=1e-6, rtol=0)
            or np.any(model.body_com.numpy() != 0)):
        raise ValueError('unsupported body, geometry scale, local frame or COM')
    static = iter(info['uld'])
    shapes = []
    for i, body in enumerate(bodies):
        mesh = model.shape_source[i]
        if mesh is None or not hasattr(mesh, 'indices') or not hasattr(mesh, 'vertices'):
            raise ValueError('only triangle meshes supported')
        if body == -1:
            source = next(static)
            if isinstance(source, dict):
                source = source['path']
            instance = 'uld'
        else:
            source = cargo_source(info, body)
            instance = instances[body]
        shapes.append(Shape(i, body, instance, source, tuple(poses[i].tolist())))
    if 'cargo_shapes' in info and [s.index for s in shapes if s.body >= 0] != info['cargo_shapes']:
        raise ValueError('shape registration differs from mesh kernel')
    return shapes


def canonical_ids(info):
    """Index raw shapes by registered body, then by approved ULD file."""
    sources = info['uld']
    instances = info['instances']
    n = len(instances)
    if (len(set(instances)) != n or len(set(sources)) != len(sources)
            or info['floor_path'] not in sources):
        raise ValueError('ambiguous instances or floor')
    indexes = []
    for k, row in enumerate(info['shape_receipt']):
        body = row['body']
        if (k != row['index'] or not -1 <= body < n
                or row['pose'] != [0., 0., 0., 0., 0., 0., 1.]):
            raise ValueError('wrong registered shape or frame')
        if body < 0:
            if row['instance'] != 'uld':
                raise ValueError('unexpected static role')
            indexes.append(n + sources.index(row['source']))
        else:
            if row['instance'] != instances[body] or row['source'] != cargo_source(info, body):
                raise ValueError('wrong body binding')
            indexes.append(body)
    if sorted(indexes) != list(range(n + len(sources))):
        raise ValueError('incomplete shape map')
    if [k for k, b in enumerate(indexes) if b < n] != info['cargo_shapes']:
        raise ValueError('wrong kernel registration')
    return np.asarray(indexes, dtype=int)


def ordered_contacts(info, rows):
    """Map a copy to body-first order. Static-first exports have zero static torque."""
    mapping = canonical_ids(info)
    result = rows.copy()
    ids = rows[:, :2].astype(int)
    if not np.array_equal(ids, rows[:, :2]) or np.any(ids < 0) or np.any(ids >= len(mapping)):
        raise ValueError('unknown shape ID')
    a, b = mapping[ids].T
    n = len(info['instances'])
    if np.any(a == b) or np.any(np.minimum(a, b) >= n):
        raise ValueError('impossible contact pair')
    swap = a > b
    result[:, :2] = np.sort(np.column_stack([a, b]), axis=1)
    result[swap, 2:5] = rows[swap, 5:8]
    result[swap, 5:8] = rows[swap, 2:5]
    result[swap, 8:11] *= -1
    result[swap, 11:13] = rows[swap, 11:13][:, ::-1]
    result[swap, 13:16] *= -1
    return result, swap
