"""Directed container-from-box rotations for axis-aligned placement.

Measured dimensions and the attachment always use the pickup box frame W,D,H.
The solver's horizontal grid uses a base face followed by a directed yaw.
Positive roll about W puts +D up and the original suction face on the side.
"""
import math
from typing import NamedTuple


class UnsupportedPlacementFace(ValueError):
    """The box has neither its +H face nor its +D face on top."""


class PlacementRotation(NamedTuple):
    yaw: float
    depth_up: bool = False

    def quaternion(self):
        s, c = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        if not self.depth_up:
            return (0., 0., s, c)
        # Rz(yaw) Rx(pi/2), in xyzw order.
        r = math.sqrt(.5)
        return (c*r, s*r, s*r, c*r)

    def base_size(self, measured_wdh):
        w, d, h = measured_wdh
        return (w, h, d) if self.depth_up else (w, d, h)

    @property
    def swapped(self):
        return bool(round(self.yaw / (math.pi/2)) % 2)

    @property
    def pose_id(self):
        return ''.join(self.extents('WDH'))

    def extents(self, measured_wdh):
        x, y, height = self.base_size(measured_wdh)
        return (y, x, height) if self.swapped else (x, y, height)


def placement_rotation(quaternion_xyzw, *, allow_depth_up=True):
    """Decode a directed grid pose. Quaternion negation preserves its rotation."""
    x, y, z, w = map(float, quaternion_xyzw)
    if not abs(x*x + y*y + z*z + w*w - 1.) <= 1e-6:
        raise ValueError('unit placement quaternion required')
    # Preserve the settled-pose tolerance independently of yaw quantization.
    if max(abs(x), abs(y)) <= 1e-8:
        depth_up = False
    elif allow_depth_up and max(abs(x-w), abs(y-z)) <= 1e-8:
        depth_up = True
    else:
        raise UnsupportedPlacementFace('unsupported placement face')
    yaw = 2*math.atan2(z, w)
    if abs(math.remainder(yaw, math.pi/2)) > 1e-6:
        raise ValueError('directed quarter turn required')
    return PlacementRotation(yaw, depth_up)
