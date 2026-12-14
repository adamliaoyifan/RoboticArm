"""Same-source, container-absolute box-volume admission with constant query work.

This module consumes admitted grids; it does not establish snapshot identity or
resample cells. All positive-volume intersections must be observed free. Face
contact is allowed, occupied-cell erosion is deliberately absent.
"""
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
import math

import numpy as np

from luggage_packing.placement_solver import (
    REASON_VOLUME_OCCUPIED, REASON_VOLUME_UNKNOWN, REASON_VOLUME_UNVERIFIED,
)


class KnownFreeVolume:
    """Two integral volumes, built once per immutable XYZ evidence snapshot."""

    def __init__(self, evidence):
        self.error = REASON_VOLUME_UNVERIFIED
        self.clearance_levels = None
        self.observer_source = (evidence or {}).get('observer_source')
        from luggage_packing.cargo_constraints import CargoConstraints
        self.cargo = CargoConstraints((evidence or {}).get('cargo_geometry_json', ()))
        if not evidence or evidence.get('error'):
            return
        try:
            self.resolution = float(evidence['resolution'])
            self.dimensions = tuple(int(evidence[key]) for key in ('nx', 'ny', 'nz'))
            self.origin = (*map(float, evidence['origin_xy']), float(evidence['floor_z']))
            if (self.resolution <= 0 or not math.isfinite(self.resolution)
                    or len(self.origin) != 3 or not all(map(math.isfinite, self.origin))
                    or min(self.dimensions) <= 0):
                return
            raw = self.cargo.sensor_states(evidence)
            states = (np.frombuffer(raw, dtype=np.uint8) if isinstance(raw, bytes)
                      else np.asarray(raw)).reshape(tuple(reversed(self.dimensions)))
            # Inactive cells are never authorization, even if their state byte
            # happened to retain an earlier free value.
            active = evidence.get('active')
            if active is None:
                active = np.ones(states.shape, dtype=bool)
            else:
                active = np.asarray(active, dtype=bool).reshape(states.shape)
            self.unknown = self._prefix(~active | ((states != 1) & (states != 2)))
            self.occupied = self._prefix(active & (states == 2))
            self.states, self.active = states, active
            if self.observer_source:
                self.clearance_levels = self.cargo.clearance_levels(evidence, states)
            self.error = None
        except (KeyError, TypeError, ValueError, OverflowError):
            return

    @staticmethod
    def _prefix(mask):
        prefix = np.pad(mask.astype(np.int32), ((1, 0),) * 3)
        for axis in range(3):
            np.cumsum(prefix, axis=axis, dtype=np.int32, out=prefix)
        return prefix

    @staticmethod
    def _count(prefix, lower, upper):
        x0, y0, z0 = lower
        x1, y1, z1 = upper
        return int(prefix[z1, y1, x1] - prefix[z0, y1, x1]
                   - prefix[z1, y0, x1] - prefix[z1, y1, x0]
                   + prefix[z0, y0, x1] + prefix[z0, y1, x0]
                   + prefix[z1, y0, x0] - prefix[z0, y0, x0])

    def __call__(self, candidate):
        return self._candidate(candidate)

    def _candidate(self, candidate, unknown_sink=None):
        if self.error:
            return self.error
        center = tuple(map(float, candidate['center_container']))
        size = (*map(float, candidate['footprint']), float(candidate['size'][2]))
        if (len(center) != 3 or len(size) != 3 or min(size) <= 0
                or not all(map(math.isfinite, (*center, *size)))):
            return REASON_VOLUME_UNVERIFIED
        if self.cargo.overlaps(center, size, np.eye(3)):
            return REASON_VOLUME_OCCUPIED
        lower, upper = [], []
        for value, extent, origin, count in zip(center, size, self.origin, self.dimensions):
            lo = (value - extent / 2 - origin) / self.resolution
            hi = (value + extent / 2 - origin) / self.resolution
            # Dimensionless roundoff allowance only; no physical padding or
            # permitted penetration. A face exactly on a voxel boundary does
            # not intersect the next cell with positive volume.
            first, stop = math.floor(lo + 1e-9), math.ceil(hi - 1e-9)
            if first < 0 or stop > count or first >= stop:
                return REASON_VOLUME_UNVERIFIED
            lower.append(first)
            upper.append(stop)
        if self._count(self.unknown, lower, upper):
            if unknown_sink is None:
                return REASON_VOLUME_UNKNOWN
            x0, y0, z0 = lower
            x1, y1, z1 = upper
            states = self.states[z0:z1, y0:y1, x0:x1]
            active = self.active[z0:z1, y0:y1, x0:x1]
            if not active.all():
                return REASON_VOLUME_UNVERIFIED
            zz, yy, xx = np.nonzero(states == 0)
            unknown_sink(zip(xx+x0, yy+y0, zz+z0))
        if self._count(self.occupied, lower, upper):
            return REASON_VOLUME_OCCUPIED
        return None

    def oriented_box(self, center, dimensions, axes, *, obstacle_margin_xyz=(0.,0.,0.)):
        return self._oriented_box(center, dimensions, axes, obstacle_margin_xyz=obstacle_margin_xyz)

    def _oriented_box(self, center, dimensions, axes, *, obstacle_margin_xyz=(0.,0.,0.), unknown_sink=None):
        """Check exactly overlapping source voxels, preserving unknown space.

        Production passes the safety envelope and a zero obstacle margin, so
        occupied cells keep half-extent resolution/2. A positive margin grows
        occupied cells only, on top of the supplied body.
        """
        from luggage_packing.placement_geometry import boxes_overlap
        if self.error: return self.error
        center, half = np.asarray(center), np.asarray(dimensions)/2
        axes, margin = np.asarray(axes), np.asarray(obstacle_margin_xyz)
        if (margin.shape!=(3,) or np.any(margin<0) or not np.isfinite(margin).all()):
            raise ValueError('NONNEGATIVE_OBSTACLE_MARGIN_REQUIRED')
        if self.cargo.overlaps(center, dimensions, axes):
            return REASON_VOLUME_OCCUPIED
        projected = np.abs(axes)@half
        grid_end = np.asarray(self.origin)+np.asarray(self.dimensions)*self.resolution
        if np.any(center-projected<np.asarray(self.origin)-1e-9) or np.any(center+projected>grid_end+1e-9):
            return REASON_VOLUME_UNVERIFIED
        low = np.maximum(0,np.floor((center-projected-margin-self.origin)/self.resolution+1e-9).astype(int))
        high = np.minimum(self.dimensions,np.ceil((center+projected+margin-self.origin)/self.resolution-1e-9).astype(int))
        x0,y0,z0=low; x1,y1,z1=high
        states = self.states[z0:z1,y0:y1,x0:x1]
        active = self.active[z0:z1,y0:y1,x0:x1]
        zz,yy,xx = np.nonzero(~active | (states!=1))
        if not len(xx):return None
        # Unknown cells stay at measured size. A positive margin grows occupied cells only.
        occupied = active[zz,yy,xx] & (states[zz,yy,xx]==2)
        centers = np.column_stack((xx+x0,yy+y0,zz+z0))*self.resolution+self.origin+self.resolution/2
        for selected, padding, reason in ((~occupied,np.zeros(3),REASON_VOLUME_UNKNOWN),
                (occupied,margin,REASON_VOLUME_OCCUPIED)):
            overlaps = boxes_overlap(centers[selected],np.full(3,self.resolution/2)+padding,
                                     center,dimensions,axes, penetration_tolerance_m=(
                                         PENETRATION_TOLERANCE_M if reason == REASON_VOLUME_OCCUPIED else 1e-12))
            if overlaps.any():
                if unknown_sink is None or reason != REASON_VOLUME_UNKNOWN:
                    return reason
                keys = np.column_stack((xx[selected]+x0, yy[selected]+y0, zz[selected]+z0))[overlaps]
                if any(not self.active[z,y,x] for x,y,z in keys):
                    return REASON_VOLUME_UNVERIFIED
                unknown_sink(keys)
        return None


def evidence_from_volume(volume):
    """Adapt an already admitted O/G volume without changing resolution/datum."""
    if volume is None:
        return None
    from dataclasses import asdict
    nx, ny, nz = volume.dimensions_xyz
    source = getattr(volume, 'source', None)
    binding = {}
    if getattr(source, 'producer', '') == 'observer' and getattr(volume, 'cargo_geometry_json', ()):
        binding['observer_source'] = asdict(source)
    return dict(resolution=volume.resolution_m, nx=nx, ny=ny, nz=nz,
                origin_xy=volume.origin_container[:2], floor_z=volume.origin_container[2],
                states=volume.states, active=volume.active,
                evidence_sources=getattr(volume, 'evidence_sources', b''),
                cargo_geometry_json=getattr(volume, 'cargo_geometry_json', ()), **binding)


class UnknownBlockerProbe:
    """Diagnostic only: find unknown keys after checking every known hard gate.

    Shares the real intersection routines and immutable grid. A successful probe
    is NOT placement admission and must never feed motion or plan issuance.
    """
    MAX_KEYS = 65536  # diagnostic compute/output bound, not a safety threshold

    def __init__(self, volume):
        self.volume = volume
        self.keys = set()
        self.complete = True

    def _collect(self, keys):
        for key in keys:
            if len(self.keys) >= self.MAX_KEYS:
                self.complete = False
                return
            self.keys.add(tuple(map(int, key)))

    def __call__(self, candidate):
        return self.volume._candidate(candidate, self._collect)

    def oriented_box(self, center, dimensions, axes, *, obstacle_margin_xyz=(0.,0.,0.)):
        return self.volume._oriented_box(center, dimensions, axes,
            obstacle_margin_xyz=obstacle_margin_xyz, unknown_sink=self._collect)
