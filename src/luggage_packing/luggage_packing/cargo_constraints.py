"""Exact versioned cargo constraints beside independently observed grid evidence.

Model projection covers only former known-free cells. Removing that projection
is legal only inside this composite consumer, which always checks exact object
geometry as well. Unknown and sensor hits are never converted or eroded.
"""
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
import json
import numpy as np
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
from luggage_description.payload_geometry.transforms import rotate_vector
from luggage_packing.placement_geometry import boxes_overlap


def rotation(quaternion):
    return np.asarray([rotate_vector(quaternion, axis) for axis in np.eye(3)]).T


class CargoConstraints:
    def __init__(self, records):
        self.records = tuple(PlacedGeometry.from_record(json.loads(row)) for row in records)
        if (len({row.geometry.object_id for row in self.records}) != len(self.records)
                or any(row.frame_id != 'container_link' for row in self.records)):
            raise ValueError('CARGO_AUTHORITY_IDENTITY_MISMATCH')
        self.boxes = tuple((np.asarray(row.collision_pose[0]),
            np.asarray(row.geometry.collision_dimensions_wdh), rotation(row.collision_pose[1]))
            for row in self.records)

    def overlaps(self, center, dimensions, axes):
        # Express the query OBB in each object's local coordinates. The object
        # becomes an axis-aligned box; the shared 15-axis SAT remains exact.
        for position, size, basis in self.boxes:
            if boxes_overlap([np.zeros(3)], size/2, basis.T@(np.asarray(center)-position),
                             dimensions, basis.T@axes, penetration_tolerance_m=PENETRATION_TOLERANCE_M)[0]:
                return True
        return False

    def clearance_levels(self, evidence, sensor_states):
        """Minimum non-contact bottom index in XY, zero for no proof.

        Call after sensor_states has verified every projection against the
        versioned OBBs. Inactive cells beyond the ceiling supply no evidence.
        """
        if (not self.records or any(r.geometry.phase not in ('placed_retained', 'settled')
                                    for r in self.records)
                or not evidence.get('evidence_sources') or evidence.get('active') is None):
            return None
        shape = (evidence['nz'], evidence['ny'], evidence['nx'])
        source = np.frombuffer(evidence['evidence_sources'], dtype=np.uint8).reshape(shape)
        active = np.asarray(evidence['active'], dtype=bool).reshape(shape)
        projected = (source == 5) & active
        sensor_free = (source == 1) & (sensor_states.reshape(shape) == 1) & active
        level = np.where(projected, np.arange(shape[0])[:, None, None]+1, 0).max(axis=0)
        complete = (~active | projected | sensor_free).all(axis=0)
        prefix = np.logical_and.accumulate(active, axis=0).sum(axis=0)
        return np.where(complete & (level < prefix), level, 0).T

    def sensor_states(self, evidence):
        raw = evidence['states']
        states = np.frombuffer(raw, dtype=np.uint8) if isinstance(raw, bytes) else np.asarray(raw, dtype=np.uint8)
        sources = evidence.get('evidence_sources', b'')
        if not sources:
            return states
        sources = np.frombuffer(sources, dtype=np.uint8) if isinstance(sources, bytes) else np.asarray(sources)
        if sources.shape != states.shape:
            raise ValueError('CARGO_PROJECTION_SOURCE_SHAPE')
        model = np.flatnonzero(sources == 5)
        if not len(model):
            return states
        if not self.records or np.any(states[model] != 2):
            raise ValueError('CARGO_PROJECTION_AUTHORITY_REQUIRED')
        nx, ny = evidence['nx'], evidence['ny']
        z, rem = np.divmod(model, nx*ny); y, x = np.divmod(rem, nx)
        resolution = evidence['resolution']
        centers = np.column_stack((x,y,z))*resolution + np.asarray((*evidence['origin_xy'], evidence['floor_z'])) + resolution/2
        covered = np.zeros(len(model), dtype=bool)
        for center, dimensions, axes in self.boxes:
            # Projection may include a touching cell (C++ outward roundoff);
            # allow numerical closure only when auditing provenance here.
            covered |= boxes_overlap(centers, np.full(3, resolution/2+2e-12), center, dimensions, axes)
        if not covered.all():
            raise ValueError('UNEXPLAINED_CARGO_PROJECTION')
        result = states.copy(); result[model] = 1
        return result
