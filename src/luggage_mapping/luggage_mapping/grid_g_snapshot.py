"""Admit G's native query grid and preserve its own surface projection."""
from dataclasses import asdict, dataclass
import json
import math

import numpy as np

from luggage_description.container_geometry import normalize_descriptor
from luggage_mapping.regions import NativeGrid
from luggage_mapping.snapshot import MapSnapshot, MapVolume
from luggage_mapping.surface import ConfirmedSurface, freeze

IDENTITY_FIELDS = ('epoch', 'revision', 'content_digest', 'voxel_digest', 'index_schema_version')


def query_identity(message):
    return tuple(getattr(message, key) for key in IDENTITY_FIELDS)


def native_grid(message):
    if message.frame_id != 'container_link':
        raise ValueError('GRID_G_CONTAINER_FRAME_REQUIRED')
    return NativeGrid(float(message.resolution),
        tuple(getattr(message.origin, axis) for axis in ('x', 'y', 'z')),
        tuple(int(v) for v in message.shape))


@dataclass(frozen=True)
class GridGConfiguration:
    """Consumer's scene/grid contract; fusion configuration comes from owner."""
    descriptor_json: bytes
    resolution_m: float

    def __post_init__(self):
        descriptor = self.descriptor()
        if (normalize_descriptor(descriptor).descriptor() != descriptor
                or not math.isfinite(self.resolution_m) or self.resolution_m <= 0):
            raise ValueError('GRID_G_CONFIGURATION_INVALID')
        # NativeGrid enforces the shared finite positive allocation bound.
        self.grid()

    @classmethod
    def from_descriptor(cls, descriptor, resolution_m):
        return cls(freeze(descriptor), float(resolution_m))

    def descriptor(self):
        return json.loads(self.descriptor_json)

    def grid(self):
        d, r = self.descriptor(), self.resolution_m
        return NativeGrid(r, (-d['length']/2, -d['width']/2, d['floor_z']),
            tuple(math.ceil(v/r) for v in (d['length'], d['width'], d['ceiling_z']-d['floor_z'])))


def assemble_snapshot(config, source, identity, patch, states, active, *, request_id):
    """Only identity-admitted FULL pages enter here; never infer G's mask."""
    from rclpy.serialization import serialize_message
    from luggage_description.frame_diagnostics import BoundaryContext
    from luggage_description.ros_frame_bindings.surfaces import surface_to_message
    grid = config.grid()
    nx, ny, nz = grid.dimensions_xyz
    count = nx*ny*nz
    if len(states) != count or len(active) != count:
        raise ValueError('GRID_G_INVALID_VOLUME_COVERAGE')
    # Validate the exact received bytes in bulk. Native grids have millions of
    # cells; Python callbacks per cell consume acquisition freshness while doing
    # the same predicates. Inactive cells must still carry unknown state zero.
    states, active = bytes(states), bytes(active)
    state_values = np.frombuffer(states, dtype=np.uint8)
    active_values = np.frombuffer(active, dtype=np.uint8)
    if (np.any(state_values > 2) or np.any(active_values > 1)
            or np.any((active_values == 0) & (state_values != 0))):
        raise ValueError('GRID_G_INVALID_VOLUME_COVERAGE')
    fields = ('state', 'contract_confidence', 'has_surface_z', 'surface_z_container',
              'has_height_above_floor', 'height_above_floor')
    d = config.descriptor()
    if (not patch.is_full or tuple(patch.origin_index_xy) != (0, 0)
            or tuple(patch.shape_xy) != (nx, ny)
            or any(len(getattr(patch, key)) != nx*ny for key in fields)
            or patch.floor_z_container != d['floor_z']
            or patch.ceiling_z_container != d['ceiling_z']):
        raise ValueError('GRID_G_INCOMPLETE_SURFACE')
    names = ('unknown', 'free', 'occupied')
    confidences = ('unknown', 'sensor', 'verified_geometry', 'initial_empty')
    state, tops, heights, confidence = [], [], [], []
    for x in range(nx):
        sr, tr, hr, cr = [], [], [], []
        for y in range(ny):
            i = x+nx*y
            s, c = patch.state[i], patch.contract_confidence[i]
            valid = s != 0
            if (s not in (0, 1, 2) or c not in (0, 1, 2, 3)
                    or (c == 3 and (s != 1 or not source.initialization_id))
                    or bool(patch.has_surface_z[i]) != valid
                    or bool(patch.has_height_above_floor[i]) != valid
                    or (not valid and (patch.surface_z_container[i] != 0.
                                       or patch.height_above_floor[i] != 0.))):
                raise ValueError('GRID_G_INVALID_SURFACE_COLUMN')
            # G's surface has its own known-column semantics. Do not replace
            # its height with O's highest occupied cell or treat unknown as floor.
            sr.append(names[s]); cr.append(confidences[c])
            tr.append(patch.surface_z_container[i] if valid else None)
            hr.append(patch.height_above_floor[i] if valid else None)
        state.append(sr); tops.append(tr); heights.append(hr); confidence.append(cr)
    declaration_only = source.observed_revision == 0
    basis = 'scene' if declaration_only else 'acquisition'
    record = dict(contract_version=2, frame_id='container_link', length_unit='m',
        stamp_ns=(source.initialization_stamp_ns if declaration_only else source.last_integrated_stamp_ns),
        time_basis=basis,
        scene_revision=source.scene_revision, request_id=request_id, kind='surface',
        map_revision=source.map_revision, geometry_hash=source.geometry_hash,
        height_datum='container_origin', origin_xy_container=list(grid.origin_container[:2]),
        resolution_m=grid.resolution_m, floor_z_container=d['floor_z'],
        ceiling_z_container=d['ceiling_z'], surface_z_container=tops, state=state,
        confidence=confidence, height_above_floor=heights, epoch=source.epoch,
        content_digest=identity.content_digest, occupancy_confirmed=True,
        change_event='', validity_generation=source.validity_generation)
    context = BoundaryContext('JOINT_G_OCC', 'cargo_map', 'joint_operation',
        request_id, source.scene_revision, 'container_link', '', basis,
        source.geometry_hash, source.map_revision)
    message = surface_to_message(record, context)
    confirmation = dict(producer='grid_g', source=asdict(source),
        query_identity=dict(zip(IDENTITY_FIELDS, query_identity(identity))),
        geometry_descriptor=d, inner_size=[d['length'],d['width'],d['ceiling_z']-d['floor_z']])
    surface = ConfirmedSurface(freeze(record), serialize_message(message), freeze(confirmation))
    volume = MapVolume(source, grid.resolution_m, grid.origin_container,
                       grid.dimensions_xyz, states, tuple(map(bool, active)))
    return MapSnapshot(source, surface, volume)
