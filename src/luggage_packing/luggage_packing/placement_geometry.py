"""Read-only attachment geometry at packing boundaries; no uncertainty growth.

Coordinates are container-absolute. The measured box rests on its observed
support; the carried enclosure is tested at release. The digest identifies the
attachment owner's complete geometry, including the selected contact relation.
"""
from dataclasses import dataclass
import itertools
import math

import numpy as np


def rotation(quaternion):
    x, y, z, w = map(float, quaternion)
    if not all(map(math.isfinite, (x,y,z,w))) or abs(x*x+y*y+z*z+w*w-1.) > 1e-6:
        raise ValueError('UNIT_PLACEMENT_QUATERNION_REQUIRED')
    return np.array(((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
        (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
        (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))))


def box_corners(center, dimensions, axes):
    local = np.asarray(tuple(itertools.product((-1.,1.), repeat=3)))*np.asarray(dimensions)/2
    return local@np.asarray(axes).T+np.asarray(center)


@dataclass(frozen=True)
class PlacementGeometry:
    measured_dimensions_wdh: tuple
    conservative_dimensions_wdh: tuple
    box_from_conservative_translation: tuple
    box_from_conservative_rotation: tuple
    geometry_digest: str

    def __post_init__(self):
        for name in ('measured_dimensions_wdh','conservative_dimensions_wdh'):
            values = tuple(map(float, getattr(self,name)))
            if len(values)!=3 or min(values)<=0 or not all(map(math.isfinite,values)):
                raise ValueError('POSITIVE_PLACEMENT_GEOMETRY_REQUIRED')
            object.__setattr__(self,name,values)
        offset = tuple(map(float,self.box_from_conservative_translation))
        axes = np.asarray(self.box_from_conservative_rotation,dtype=float)
        if (len(offset)!=3 or not all(map(math.isfinite,offset)) or axes.shape!=(3,3)
                or not np.allclose(axes.T@axes,np.eye(3),atol=1e-9,rtol=0)
                or abs(np.linalg.det(axes)-1)>1e-9 or not self.geometry_digest):
            raise ValueError('BOUND_PLACEMENT_GEOMETRY_REQUIRED')
        object.__setattr__(self,'box_from_conservative_translation',offset)
        object.__setattr__(self,'box_from_conservative_rotation',tuple(map(tuple,axes)))

    def at_release(self, center_container, quaternion_xyzw_container, release_gap_m):
        if not math.isfinite(release_gap_m) or release_gap_m<0:
            raise ValueError('NONNEGATIVE_RELEASE_GAP_REQUIRED')
        axes = rotation(quaternion_xyzw_container)
        center = np.asarray(center_container)+axes@np.asarray(self.box_from_conservative_translation)
        center = center+np.array((0.,0.,release_gap_m))
        return center, axes@np.asarray(self.box_from_conservative_rotation)


def boxes_overlap(centers, half_extents, center, dimensions, axes, *, penetration_tolerance_m=1e-12):
    """Strict positive-volume OBB/AABB overlap via all 15 separating axes.

    Collision consumers pass the shared 1mm tolerance explicitly. The strict
    default remains for provenance, unknown coverage and free-space proofs;
    these are not collision permissions. Axes are normalized so the argument
    has units of metres, independent of orientation.
    """
    if not np.isfinite(penetration_tolerance_m) or penetration_tolerance_m < 0:
        raise ValueError("INVALID_PENETRATION_TOLERANCE")
    centers = np.asarray(centers,dtype=float).reshape(-1,3)
    half_extents = np.asarray(half_extents,dtype=float)
    axes = np.asarray(axes,dtype=float)
    half = np.asarray(dimensions)/2
    delta = centers-np.asarray(center)
    overlap = np.ones(len(centers),dtype=bool)
    tests = [*np.eye(3), *axes.T]
    tests.extend(np.cross(a,b) for a in np.eye(3) for b in axes.T)
    for axis in tests:
        norm = np.linalg.norm(axis)
        if norm<1e-12: continue
        axis = axis/norm
        radius = np.abs(axis)@half_extents+np.abs(axes.T@axis)@half
        overlap &= np.abs(delta@axis)<radius-penetration_tolerance_m
    return overlap
