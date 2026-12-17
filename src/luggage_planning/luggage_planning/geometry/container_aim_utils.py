#!/usr/bin/env python3
"""Geometry helpers for aiming camera_depth_optical_frame at the container opening."""

from __future__ import division

import math


def _normalize(vec):
    norm = math.sqrt(sum(v * v for v in vec))
    if norm < 1e-9:
        raise ValueError("zero-length vector")
    return [v / norm for v in vec]


def _cross(a, b):
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def look_at_quaternion(eye, target, up=(0.0, 0.0, 1.0)):
    """Return quaternion (x,y,z,w) for optical frame: +Z from eye toward target."""
    z_axis = _normalize([target[i] - eye[i] for i in range(3)])
    up_proj = up[:]
    if abs(_dot(z_axis, up_proj)) > 0.95:
        up_proj = [0.0, 1.0, 0.0]
    x_axis = _normalize(_cross(up_proj, z_axis))
    y_axis = _cross(z_axis, x_axis)

    rot = [
        [x_axis[0], y_axis[0], z_axis[0]],
        [x_axis[1], y_axis[1], z_axis[1]],
        [x_axis[2], y_axis[2], z_axis[2]],
    ]
    trace = rot[0][0] + rot[1][1] + rot[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rot[2][1] - rot[1][2]) / s
        y = (rot[0][2] - rot[2][0]) / s
        z = (rot[1][0] - rot[0][1]) / s
    elif rot[0][0] > rot[1][1] and rot[0][0] > rot[2][2]:
        s = math.sqrt(1.0 + rot[0][0] - rot[1][1] - rot[2][2]) * 2.0
        w = (rot[2][1] - rot[1][2]) / s
        x = 0.25 * s
        y = (rot[0][1] + rot[1][0]) / s
        z = (rot[0][2] + rot[2][0]) / s
    elif rot[1][1] > rot[2][2]:
        s = math.sqrt(1.0 + rot[1][1] - rot[0][0] - rot[2][2]) * 2.0
        w = (rot[0][2] - rot[2][0]) / s
        x = (rot[0][1] + rot[1][0]) / s
        y = 0.25 * s
        z = (rot[1][2] + rot[2][1]) / s
    else:
        s = math.sqrt(1.0 + rot[2][2] - rot[0][0] - rot[1][1]) * 2.0
        w = (rot[1][0] - rot[0][1]) / s
        x = (rot[0][2] + rot[2][0]) / s
        y = (rot[1][2] + rot[2][1]) / s
        z = 0.25 * s
    return [x, y, z, w]
