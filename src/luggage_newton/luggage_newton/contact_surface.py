"""Offline distance from the suction footprint to the physical carryon, in metres."""
from hashlib import sha256
from pathlib import Path
import xml.etree.ElementTree as ET

import newton_distance
import numpy as np
from scipy.spatial.transform import Rotation

from .inputs import RELEASE, checked, fixture


# Numerical contact band at the suction face only. Never inflate collision shapes.
SUCTION_GAP_TOLERANCE_M = 0.0001


def _clip(vertices, axis, sign, limit):
    polygon = []
    for a, b in zip(vertices[-1:] + vertices[:-1], vertices):
        start, end = sign * a[axis] - limit, sign * b[axis] - limit
        if (start > 0) != (end > 0):
            polygon.append(a + start / (start - end) * (b - a))
        if end <= 0:
            polygon.append(b)
    return polygon


def axial_gap(triangles, half_xy):
    """First contact along local +Z. Clipping also catches triangles spanning the patch."""
    half = np.asarray(half_xy)
    if (half.shape != (2,) or not np.all(np.isfinite(half) & (half > 0))
            or triangles.ndim != 3 or triangles.shape[1:] != (3, 3)
            or not np.isfinite(triangles).all()):
        raise ValueError('invalid suction geometry')
    xy = triangles[:, :, :2]
    overlap = np.all((xy.min(1) <= half) & (xy.max(1) >= -half), axis=1)
    gap = np.inf
    for triangle in triangles[overlap]:
        polygon = list(triangle)
        for axis, extent in enumerate(half):
            for sign in (-1, 1):
                polygon = _clip(polygon, axis, sign, extent)
        if polygon:
            gap = min(gap, min(p[2] for p in polygon))
    return gap


def _mesh(path, pin):
    raw = Path(path).read_bytes()
    count = int.from_bytes(raw[80:84], 'little')
    if sha256(raw).hexdigest() != pin or not count or len(raw) != 84 + 50 * count:
        raise ValueError('invalid contact mesh')
    triangles = np.ndarray((count, 3, 3), dtype='<f4', buffer=raw, offset=96, strides=(50, 12, 4))
    return triangles.reshape(-1, 3).astype(float)


def _frame(element):
    origin = element.find('origin')
    xyz, rpy = (np.fromstring(origin.attrib[key], sep=' ') for key in ('xyz', 'rpy'))
    return xyz, Rotation.from_euler('xyz', rpy)


class ContactSurface:
    def __init__(self, carryon, plate_in_tcp, half_xy):
        self.points = np.ascontiguousarray(carryon, dtype=float)
        self.box = newton_distance.Tree(self.points)
        self.plate = newton_distance.Tree(np.ascontiguousarray(plate_in_tcp, dtype=float))
        self.half_xy = half_xy

    @classmethod
    def load(cls, assets, ms, model):
        if model.contact_frame != 'suction_contact_frame' or model.footprint_type != 'rectangle':
            raise ValueError('unsupported contact frame or footprint')
        assets = Path(assets)
        info, _ = fixture(assets, ms)
        release = checked(assets/'release.json', RELEASE)
        robot = checked(assets/'robot/manifest.json', release['s20_manifest_sha256'])
        raw = (assets/'fk/scene.urdf').read_bytes()
        if sha256(raw).hexdigest() != release['evidence_sha256']['fk/scene.urdf']:
            raise ValueError('unapproved contact frame')
        xml = ET.fromstring(raw)
        pivot, tcp = _frame(xml.find("./joint[@name='suction_contact_frame_joint']"))
        url = 'package://luggage_description/meshes/suction_panel/p04.stl'
        part, = robot['assets'][url]['files']
        plate = _mesh(assets/'robot'/part['file'], part['sha256'])
        collision, = (c for c in xml.findall("./link[@name='suction_panel']/collision")
                      if c.find('geometry/mesh').get('filename') == url)
        origin, rotation = _frame(collision)
        points = tcp.inv().apply(rotation.apply(plate) + origin - pivot)
        return cls(_mesh(info['cargo'], info['sha256'][info['cargo']]),
                   points, model.footprint_half_xy_m)

    def gaps(self, centre, orientation, tcp):
        box = Rotation.from_quat(orientation)
        tool = Rotation.from_quat(tcp.orientation_xyzw)
        relative = (tool.inv() * box).as_matrix()
        offset = tool.inv().apply(np.subtract(centre, tcp.position_m))
        points = self.points @ relative.T + offset
        gap = axial_gap(points.reshape(-1, 3, 3), self.half_xy)
        plate, _, _ = newton_distance.distance(
            self.box, self.plate, relative.T, -relative.T @ offset, np.inf)
        return gap, plate
