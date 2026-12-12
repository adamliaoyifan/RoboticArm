"""Offline labelled, complete face patches. The fitter has no access to fixture truth."""
import io
import json
import math

import numpy as np
from scipy.spatial.transform import Rotation

from ..cases.archive import canonical, digest


def _world_pose(transform):
    return Rotation.from_quat(transform['quaternion_xyzw']), np.asarray(transform['translation'])


def sample_fixture(path, fixture, bodies, world_from_container, samples_per_edge):
    """Create the noiseless WORLD recording before opening the separate gauge file."""
    world, origin = _world_pose(world_from_container)
    u, v = np.meshgrid(*[np.linspace(-.5, .5, samples_per_edge)] * 2, indexing='ij')
    planes = dict(top=np.stack([u, v, np.full_like(u, .5)], -1),
                  minus_x=np.stack([np.full_like(u, -.5), u, v], -1))
    arrays = {}
    for box in fixture['old_boxes']:
        orientation = Rotation.from_quat(box['quaternion_xyzw_container'])
        for face in box['visible_faces']:
            local = planes[face] * bodies[box['body']]['dimensions']
            points = orientation.apply(local.reshape(-1, 3)) + box['center_container']
            arrays[box['id'] + '/' + face] = (world.apply(points) + origin).reshape(local.shape)
    np.savez_compressed(path, **arrays)


def _span(patch, axis):
    edges = np.moveaxis(patch, axis, 0)
    return (edges[-1] - edges[0]).mean(axis=0)


def fit_faces(faces, gauge=None):
    """Infer the basis from labelled edges and centre from measured opposite edges.

    Only synthetic, axis-tagged, complete rectangular faces are supported. A top
    patch alone does not establish the box bottom, even when it looks flat.
    """
    if 'top' not in faces or set(faces) - {'top', 'minus_x'}:
        raise ValueError('C2_FACE_LABEL')
    for patch in faces.values():
        if (patch.ndim != 3 or patch.shape[2] != 3 or min(patch.shape[:2]) < 2
                or not np.isfinite(patch).all()):
            raise ValueError('C2_INVALID_PATCH')
    top = faces['top']
    x, y = _span(top, 0), _span(top, 1)
    length, width = np.linalg.norm(x), np.linalg.norm(y)
    normal = np.cross(x, y)
    if min(length, width, np.linalg.norm(normal)) <= 1e-10:
        raise ValueError('C2_DEGENERATE_PATCH')
    normal /= np.linalg.norm(normal)
    basis = np.column_stack([x / length, np.cross(normal, x / length), normal])
    top_center = top.mean(axis=(0, 1))
    observed = dict(top_center_container=top_center.tolist(), top_normal_container=normal.tolist(),
                    footprint_size=[float(length), float(width)],
                    samples={k: int(p.size // 3) for k, p in faces.items()})
    unknown = sorted({'bottom', 'plus_x', 'minus_x', 'plus_y', 'minus_y'} - faces.keys())
    result = dict(observed=observed, unknown_faces=unknown, load_capacity='unknown',
                  gauge_dimensions=gauge, status='underdetermined', rigid_body=None)
    height = None
    if 'minus_x' in faces:
        height = float(np.dot(_span(faces['minus_x'], 1), normal))
        observed['side_height'] = height
    if gauge is not None:
        if np.shape(gauge) != (3,) or not np.isfinite(gauge).all() or min(gauge) <= 0:
            raise ValueError('C2_INVALID_GAUGE')
        if height is None:
            height = gauge[2]
        if not np.allclose([length, width, height], gauge, atol=1e-8, rtol=0):
            raise ValueError('C2_GAUGE_CONFLICT')
    if height is None:
        return result
    if height <= 0:
        raise ValueError('C2_SIDE_DIRECTION')
    center = top_center - normal * height / 2
    dimensions = np.array([length, width, height])
    residuals = []
    for name, patch in faces.items():
        local = (patch.reshape(-1, 3) - center) @ basis
        plane = local[:, 2] - height / 2 if name == 'top' else local[:, 0] + length / 2
        residuals.append(np.maximum(abs(plane), (abs(local) - dimensions / 2).max(axis=1)))
    residuals = np.sort(np.concatenate(residuals))
    result['residual_p95_m'] = float(residuals[math.ceil(.95 * len(residuals)) - 1])
    result['residual_max_m'] = float(residuals[-1])
    if result['residual_max_m'] > 1e-8:
        raise ValueError('C2_PATCH_INCONSISTENT')
    source = 'top_and_minus_x' if 'minus_x' in faces else 'top_and_gauge'
    result.update(status='fitted', rigid_body=dict(center_container=center.tolist(),
                  quaternion_xyzw_container=Rotation.from_matrix(basis).as_quat().tolist(),
                  dimensions=dimensions.tolist(), source=source))
    return result


def reconstruct(path, gauges_path, world_from_container, scan_hash, gauge_hash):
    """Read a sealed raw scan and independent gauges. Never fill free space."""
    raw_scan, raw_gauges = path.read_bytes(), gauges_path.read_bytes()
    if digest(raw_scan) != scan_hash or digest(raw_gauges) != gauge_hash:
        raise ValueError('C2_SURVEY_DIGEST')
    gauges = json.loads(raw_gauges)
    world, origin = _world_pose(world_from_container)
    groups = {}
    with np.load(io.BytesIO(raw_scan), allow_pickle=False) as archive:
        for key in archive.files:
            label, face = key.split('/')
            patch = archive[key]
            points = world.inv().apply(patch.reshape(-1, 3) - origin)
            groups.setdefault(label, {})[face] = points.reshape(patch.shape)
    measurements = gauges['measurements']
    if measurements.keys() - groups.keys():
        raise ValueError('C2_UNMATCHED_GAUGE')
    objects = {label: fit_faces(faces, measurements.get(label)) for label, faces in groups.items()}
    return dict(schema='packing.reconstruction.v1', frame_id='container_link',
                source=dict(scan_sha256=scan_hash, gauge_sha256=gauge_hash,
                            gauge_source=gauges['source'], world_from_container=world_from_container),
                input_error_bounds_m=dict(synthetic_point=0., gauge=gauges['error_bound_m']),
                unobserved_space='unknown', objects=objects)


def diagnose_recording(case):
    """Summarize C1 evidence by observed surface and active 3D layer, without fitting."""
    record = json.loads(case.record_json)
    arrays = case.arrays()
    states, active = arrays['states'], arrays['active'].astype(bool)
    grid = case.metadata['volume']
    occupied = np.asarray(record['state']) == 'occupied'
    heights = np.asarray(record['surface_z_container'], dtype=float)[occupied]
    per_layer = {name: ((states == code) & active).sum(axis=(1, 2)).tolist()
                 for code, name in enumerate(('unknown', 'free', 'occupied'))}
    return dict(case_sha256=digest(canonical(case.checksums())), source=case.metadata['source'],
                floor_z_container=record['floor_z_container'],
                ceiling_z_container=record['ceiling_z_container'],
                observed=dict(occupied_columns=int(occupied.sum()),
                              unknown_columns=int((np.asarray(record['state']) == 'unknown').sum()),
                              surface_z_range_container=[float(heights.min()), float(heights.max())]
                              if heights.size else None),
                volume=dict(origin_container=grid['origin_container'], resolution_m=grid['resolution_m'],
                            active_cells_by_z=per_layer), rigid_bodies=None, load_capacity='unknown',
                missing=['independent_dimensions', 'labelled_rescan', 'load_measurements'],
                physical_reconstruction='not_evaluated')
