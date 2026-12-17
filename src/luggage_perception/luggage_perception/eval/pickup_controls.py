"""Repeatable synthetic controls, isolated from the production search."""
import hashlib
from itertools import product

import numpy as np

from luggage_perception.semantic_point_filter import CameraIntrinsics
from .dynamic_suction_renderer import (
    DEFAULT_CAMERA, NadirRenderer, make_b1_case, make_b2_case, make_b4_case)
from .pickup_samples import Capture

SEEDS = (11, 23, 47, 83, 101)


class CompleteView(NadirRenderer):
    def render_planes(self, planes, **kwargs):
        kwargs.update(missing_frac=0., outlier_frac=0.)
        return super().render_planes(planes, **kwargs)


def capture(case, defect=None):
    x0, y0, x1, y1 = case.bbox
    depth = case.depth_mm.copy()
    mask = np.zeros(depth.shape, bool)
    mask[y0:y1, x0:x1] = True
    k = CameraIntrinsics(*(DEFAULT_CAMERA[key] for key in ('fx', 'fy', 'cx', 'cy')),
                         depth.shape[1], depth.shape[0])
    x, y = int(k.cx), int(k.cy)
    if defect == 'missing':
        depth[y, x] = 0
    elif defect == 'mask':
        mask[y, x] = False
    elif defect == 'arm':
        mask[y-3:y+4, x0:x+2] = False
    elif defect == 'edge':
        mask[:, x+15:] = False
    return Capture(10**9, depth, mask, k, case.mat4)


def cases():
    for args in product((0, 5), (0, 30), (0, 2), SEEDS):
        case, _ = make_b1_case(CompleteView(), *args, 1.)
        yield case.case_id, 'flat', capture(case), case, 0.
    for height, angle, seed in product((6, 20), (0, 45), SEEDS):
        case, _ = make_b2_case(CompleteView(), height, angle, 0, seed, 1.)
        yield case.case_id, 'step', capture(case), case, 0.
    for kind, seed in product(('ridge','fold','seam','sparse','checkerboard','too_small'), SEEDS):
        case = make_b4_case(NadirRenderer(), kind, seed, 1.)
        yield case.case_id, 'unsealable', capture(case), case, 0.
    for defect, angle in product(('missing', 'mask', 'arm', 'edge'), (0, 45)):
        case, _ = make_b1_case(CompleteView(), 0, 0, 0, 11, 1.)
        for kind, damage in (('restored', None), ('defect', defect)):
            yield f'{defect}_{angle}_{kind}', kind, capture(case, damage), case, np.deg2rad(angle)


def fingerprints():
    entries = {}
    for name, kind, frame, case, yaw in cases():
        if name in entries:
            raise ValueError(f'duplicate synthetic case {name}')
        digest = hashlib.sha256()
        for field in (frame.depth, frame.mask, frame.transform):
            digest.update(field.tobytes())
        entries[name] = dict(kind=kind, yaw_rad=yaw, sha256=digest.hexdigest())
    return entries
