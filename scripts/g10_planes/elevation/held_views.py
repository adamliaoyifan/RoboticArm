"""Controlled S3/S5 feedback on the S0 grid. Container coordinates are absolute metres."""
from dataclasses import asdict, replace
from hashlib import sha256
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from luggage_mapping.height_evidence import build_height_evidence
from luggage_mapping.height_rays import ErrorBudget
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.source import source_lifecycle_progress
from luggage_mapping.surface import freeze
from .held_fixture import CAMERA, INNER, camera_frame, empty_map, fixture_calibration, integrate
from ..integration.support.observed_release import (
    _CAMERA, _OPTICAL, _OneFramePort, _camera, _columns, _probe, settle_body,
)


def support_calibration(pads):
    """Horizontal, disjoint, coplanar fixture tops. Only depth is quantized."""
    if len(pads) not in (1, 2) or len({p[0] for p in pads if p[0]}) != len(pads):
        raise ValueError('UNIQUE_SUPPORTS_REQUIRED')
    bounds = np.asarray([p[1] for p in pads], dtype=float)
    z = pads[0][2]
    if (bounds.shape != (len(pads), 4) or not np.isfinite(bounds).all()
            or (bounds[:, :2] >= bounds[:, 2:]).any()
            or any(p[2] != z for p in pads) or not 0 < z <= INNER[2]-.75
            or len(pads) == 2 and (bounds[:, :2].max(0) < bounds[:, 2:].min(0)).all()):
        raise ValueError('INVALID_SUPPORT_GEOMETRY')
    cx, cy = (bounds[:, :2].min(0) + bounds[:, 2:].max(0))/2
    return replace(fixture_calibration(cx, cy, z+.75),
                   errors=ErrorBudget(0., 0., 0., CAMERA['depth_scale_m']/2, 0.))


def _pixels(frame, keep):
    return dict(frame, **{name: [value for value, use in zip(frame[name], keep, strict=True) if use]
                          for name in ('raw_indices', 'raw_depth', 'points_m', 'instance_ids')})


def _support_frames(source, pads, *, numbers=(1, 2, 3), dropout=False):
    calibration = support_calibration(pads)
    surfaces = [(*b, z) for _, b, z in pads]
    frames = []
    for number in numbers:
        stamp = number * 100_000_000
        origin = calibration.stations[(number-1) % 2][1]
        frame = camera_frame(source, origin, stamp, surfaces)
        # Independently identified fixture tags apply only to measured pixels.
        x, y, _ = (np.asarray(frame['points_m']) @ _OPTICAL + origin).T
        tags = np.full(len(x), '', dtype=object)
        for name, (x0, y0, x1, y1), _ in pads:
            tags[(x0 <= x) & (x < x1) & (y0 <= y) & (y < y1)] = name
        frame['instance_ids'] = tags.tolist()
        if dropout and number == 2:
            # Fixed R08 sensor fault. Mask four pixels before integration.
            v, u = np.divmod(frame['raw_indices'], CAMERA['width'])
            frame = _pixels(frame, ~((76 <= u) & (u <= 77) & (78 <= v) & (v <= 79)))
        frames.append(frame)
    return tuple(frames)


def _view(directory, i, raw, *, prior=None):
    """Withdraw stale free evidence in a private view. Raw O pages stay immutable."""
    window = directory/str(i)
    config = ObserverConfiguration.load(directory/'geometry.yaml', directory/'observer.yaml')
    identity = yaml.safe_load((window/'observer-reply.yaml').read_bytes())['after']
    shape = config.dimensions_xyz[::-1]
    states, sources = (np.fromfile(window/name, dtype='u1').reshape(shape)
                       for name in ('states.bin', 'sources.bin'))
    occupied = (states == 2) & (sources == 1)
    mask = sources == 2
    if prior is None:
        # Pre-release, only revoke declared free beneath measured tops.
        mask &= np.logical_or.accumulate(occupied[::-1], axis=0)[::-1]
    else:
        # Post-release, declarations expire throughout this one-item fixture.
        # Retire prior measured free evidence only where a new hit occludes it.
        old_states = np.frombuffer(prior.volume.states, dtype='u1').reshape(shape)
        old_sources = np.frombuffer(prior.volume.evidence_sources, dtype='u1').reshape(shape)
        new_hits = occupied & (old_states != 2)
        shadow = np.logical_or.accumulate(new_hits[::-1], axis=0)[::-1]
        mask |= shadow & (old_states == 1) & (old_sources == 1) & (states == 1)
    states[mask] = sources[mask] = 0
    columns = _columns(window/'columns.csv')
    known = np.count_nonzero((states == 1) | (states == 2), axis=0)
    for c in columns:
        c['known_count'] = int(known[c['y'], c['x']])
    view = assemble_snapshot(config, identity, raw.source.validity_generation, columns, states.tobytes(),
                             evidence_sources=sources.tobytes(), scene_revision=raw.source.scene_revision,
                             request_id=raw.surface.record()['request_id'])
    (window/'view.json').write_bytes(freeze(asdict(view.source)))
    return view


def observe_support(directory, binary, *, pads):
    """Return a measured support snapshot, S1 layers and the exact replay inputs."""
    directory = Path(directory)
    initial = empty_map(INNER)
    frames = _support_frames(initial.source, pads)
    (raw, inputs), = integrate(directory, binary, initial, [frames])
    snapshot = _view(directory, 0, raw)
    calibration = support_calibration(pads)
    evidence = build_height_evidence(snapshot, calibration=calibration, **inputs)
    (directory/'calibration.json').write_bytes(freeze(asdict(calibration)))
    (directory/'evidence.json').write_bytes(freeze(asdict(evidence)))
    return snapshot, evidence, frames


def _contact(body, wdh, pads):
    """Clip the actual settled underside against each physical fixture rectangle."""
    axes = Rotation.from_quat(body.quaternion_xyzw).as_matrix()
    across = 2 if axes[2, 1] > axes[2, 2] else 1
    xy = body.translation[:2]
    corners = np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)])
    dimensions = np.array([wdh[0], wdh[across]])
    box = np.float32(xy + (corners*dimensions/2) @ axes[:2, [0, across]].T)
    pieces, areas = [], {}
    for name, (a, b, c, d), _ in pads:
        pad = np.float32([[a, b], [c, b], [c, d], [a, d]])
        area, polygon = cv2.intersectConvexConvex(box, pad)
        if area <= 0:
            raise ValueError('MISSING_PHYSICAL_PAD_CONTACT')
        areas[name] = area
        pieces.append(polygon)
    hull = cv2.convexHull(np.concatenate(pieces))
    ratio = sum(areas.values())/np.prod(dimensions)
    if ratio < .6 or cv2.pointPolygonTest(hull, xy, False) <= 0:
        raise ValueError('UNSUPPORTED_FEEDBACK_POSE')
    return dict(area_m2=areas, ratio=ratio)


def _image(source, body, wdh, pads, stamp, occluded, path):
    """S0 ceiling camera with opaque pads in the same first-return depth image."""
    eye, depth, _ = _camera(body, wdh, INNER, 0., occluded)
    v, u = np.indices(depth.shape)
    rx, ry = (u-_CAMERA['cx'])/_CAMERA['fx'], (v-_CAMERA['cy'])/_CAMERA['fy']
    for _, (x0, y0, x1, y1), z in pads:
        distance = eye[2]-z
        x, y = rx*distance, -ry*distance
        mask = (x0 <= x) & (x < x1) & (y0 <= y) & (y < y1)
        depth[mask] = np.minimum(depth[mask], distance)
    np.save(path/f'depth-{stamp}.npy', depth)
    # Match S0's exclusion of the structural floor and side walls.
    wall = np.minimum(INNER[0]/(2*abs(rx)), INNER[1]/(2*abs(ry)))
    returns = depth < np.minimum(wall, INNER[2])
    points = np.stack((rx*depth, ry*depth, depth), axis=-1)[returns]
    return dict(sensor_id='held-ceiling-depth', observation_id=f'post-{stamp}',
                optical_frame='held_ceiling_optical', clock_domain=source.clock_domain,
                geometry_hash=source.geometry_hash, epoch=int(source.epoch), stamp_ns=stamp,
                transform=dict(stamp_ns=stamp, translation=eye.tolist(),
                               rotation=_OPTICAL.ravel().tolist()), points_m=points.tolist())


def observe_placed(released, planned, wdh, *, initial, frames, pads, binary,
                   release_ns, settled_ns, path, fault=None):
    """Replay the measured owner, then observe the released rigid body from actual FK."""
    path = Path(path)
    path.mkdir(parents=True, exist_ok=True)
    request = dict(release_container=asdict(released), planned_container=asdict(planned),
                   wdh=wdh, pads=pads, inner=INNER, floor_z_container=0., pitch=.02, fault=fault,
                   release_ns=release_ns, settled_ns=settled_ns, camera=_CAMERA)
    with (path/'observation_input.json').open('x') as f:
        json.dump(request, f, allow_nan=False)
    result = dict(accepted=False, reason=None, overlap_rejected=False, coverage=None,
                  release_ns=release_ns, settled_ns=settled_ns, fault=fault,
                  before=asdict(initial.source), raw=None, after=None, next_query=None, records={})
    try:
        if fault not in (None, 'missing', 'old', 'before_settle', 'occluded', 'offset', 'wrong_top', 'one_frame'):
            raise ValueError('UNKNOWN_OBSERVATION_FAULT')
        if not initial.source.last_integrated_stamp_ns < release_ns < settled_ns:
            raise ValueError('INVALID_RELEASE_RETREAT_ORDER')
        declared = empty_map(INNER)
        expected = (_support_frames(declared.source, pads, numbers=(1, 2, 3, 4), dropout=True)
                    if len(frames) == 4 else _support_frames(declared.source, pads))
        if tuple(frames) != expected:
            raise ValueError('SUPPORT_FRAME_MISMATCH')
        body, fall, face, tilt = settle_body(released, wdh, pads[0][2], .02, fault)
        truth = dict(release_container=asdict(released), settled_container=asdict(body),
                     wdh=wdh, top_face=face, release_tilt_rad=tilt, fall_ns=fall)
        result['truth'] = truth
        (path/'truth.json').write_bytes(freeze(truth))
        result['contact'] = _contact(body, wdh, pads)
        observed = initial
        if fault != 'missing':
            # Three earlier free rays give 3*log(.4/.6) in O. One hit adds
            # log(.7/.3), still negative. Observe twice at 30 Hz, integrating
            # both raw captures without resetting or editing the owner.
            period_ns = 33_333_333
            stamp = max(settled_ns, release_ns+fall) + period_ns
            if fault == 'old':
                stamp = release_ns
            elif fault == 'before_settle':
                stamp = settled_ns-1
            stamps = (stamp-period_ns,) if fault == 'one_frame' else (stamp-period_ns, stamp)
            captures = [_image(initial.source, body, wdh, pads, t, fault == 'occluded', path)
                        for t in stamps]
            frame, stamp = captures[-1], stamps[-1]
            (path/'frame.json').write_bytes(freeze(frame))
            root = path/'replay'
            (prior, _), (raw, inputs) = integrate(root, binary, declared, (frames, captures))
            restored = _view(root, 0, prior)
            if (initial.source != restored.source or initial.volume != restored.volume
                    or initial.surface.identity != restored.surface.identity):
                raise ValueError('SUPPORT_SNAPSHOT_MISMATCH')
            observed = _view(root, 1, raw, prior=restored)
            receipts = [{k: v for k, v in r.items() if k != 'profile'} for r in inputs['receipts']]
            for r, capture in zip(receipts, captures, strict=True):
                if (r['status'] != 'INTEGRATED' or r['input_stamp_ns'] != capture['stamp_ns']
                        or r['hit_keys'] <= 0 or r['accepted_points'] != len(capture['points_m'])
                        or r['frame_sha256'] != sha256(freeze(capture)).hexdigest()):
                    raise ValueError('POST_CAPTURE_NOT_INTEGRATED')
            result['receipts'] = receipts
            result['receipt'] = receipts[-1]
            result['raw'] = dict(stamp_ns=stamp, intrinsics=_CAMERA, transform=frame['transform'],
                                 frame_sha256=sha256(freeze(frame)).hexdigest(),
                                 optical_returns=len(frame['points_m']))
            result['native'] = asdict(raw.source)
            result['withdrawn_declared_cells'] = raw.volume.evidence_sources.count(2)
            result['withdrawn_sensor_free_cells'] = (raw.volume.evidence_sources.count(1)
                                                     - observed.volume.evidence_sources.count(1))
            for label, view in (('native_', raw), ('', observed)):
                (path/f'{label}states.bin').write_bytes(view.volume.states)
                (path/f'{label}sources.bin').write_bytes(view.volume.evidence_sources)
            if (not source_lifecycle_progress(initial.source, observed.source)
                    or observed.source.last_integrated_stamp_ns != stamp
                    or observed.source.map_revision <= initial.source.map_revision
                    or observed.source.observed_revision != initial.source.observed_revision+len(captures)
                    or 2 in observed.volume.evidence_sources):
                raise ValueError('OBSERVER_SOURCE_DID_NOT_ADVANCE')
        result['after'] = asdict(observed.source)
        port = _OneFramePort(observed, planned, wdh, release_ns, result['records'])
        try:
            adopted = port.adopt_observed_release(settled_ns)
        finally:
            result['coverage'] = port.last_release_coverage
        before = result['empty_query'] = _probe(initial, planned, wdh)
        after = result['next_query'] = _probe(adopted, planned, wdh)
        if (not before['accepted'] or after['accepted'] or after['reason'] != 'edge_occupied_overlap'
                or after['penetration_columns'] <= 0):
            raise ValueError('NEXT_PLACEMENT_OVERLAP_NOT_CONFIRMED')
        result.update(accepted=True, overlap_rejected=True)
    except ValueError as error:
        result['reason'] = str(error)
    (path/'result.json').write_bytes(freeze(result))
    return result
