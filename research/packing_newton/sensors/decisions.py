"""Humble-only observation checks at the C1 archive boundary."""
from dataclasses import dataclass
import json

import numpy as np

from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.phases import PLACE_RELEASE_GAP_M
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.placement_prior.contracts import Transform

from ..cases import read_case
from .handoff import ACTIONS


VIEWS = ('initial', 'settled', 'return')


@dataclass(frozen=True)
class Measurement:
    """Independent F3 next-box control. No prior box pose enters admission."""

    dimensions: tuple
    target: Transform
    world_from_container: Transform

    @classmethod
    def from_fixture(cls, data):
        f3 = data['fixtures']['F3']
        world = data['scene']['world_from_container']
        return cls(tuple(data['bodies'][f3['next_body']]['dimensions']),
                   Transform(tuple(f3['next_target_center_container']), tuple(f3['next_quaternion_xyzw_container'])),
                   Transform(tuple(world['translation']), tuple(world['quaternion_xyzw'])))


def admit_next(snapshot, measurement, store):
    dimensions = measurement.dimensions
    tool = freeze_geometry(dimensions, (0., 0., dimensions[2]/2), (1., 0., 0., 0.),
                           load_attachment_geometry_policy())
    gate = BoundPlacementAdmission(snapshot.surface, snapshot.volume, measurement.world_from_container,
                                   release_gap_m=PLACE_RELEASE_GAP_M, replay_store=store)
    result = gate.check(tool, measurement.target, candidate_id='fixed-next')
    return dict(accepted=bool(result['accepted']), reason=result['reason'],
                support_ratio=float(result['support_ratio']) if 'support_ratio' in result else None,
                replay_sha256=result['replay_sha256'])


def volume_counts(snapshot, measurement):
    volume = snapshot.volume
    center = np.array(measurement.target.translation)
    half = np.array(measurement.dimensions)/2
    limits = (np.stack([center-half, center+half])-volume.origin_container)/volume.resolution_m
    x, y, z = np.floor(limits[0]+1e-9).astype(int)
    end_x, end_y, end_z = np.ceil(limits[1]-1e-9).astype(int)
    if min(x, y, z) < 0 or np.any(np.array([end_x, end_y, end_z]) > volume.dimensions_xyz):
        raise ValueError('N4_TARGET_OUT_OF_RANGE')
    grid = np.frombuffer(volume.states, np.uint8).reshape(volume.dimensions_xyz[::-1])
    roi = grid[z:end_z, y:end_y, x:end_x]
    return {key: int((roi == value).sum()) for value, key in enumerate(('unknown', 'free', 'occupied'))}


def compare_maps(left_path, right_path):
    left, right = read_case(left_path), read_case(right_path)
    a, b = (json.loads(case.record_json) for case in (left, right))
    la, ra = left.arrays(), right.arrays()
    if left.metadata['volume'] != right.metadata['volume']:
        raise ValueError('N4_GRID_MISMATCH')
    keys = ('config_digest', 'geometry_hash', 'epoch', 'map_revision', 'observed_revision',
            'last_integrated_stamp_ns', 'scene_revision', 'clock_domain')
    if any(left.metadata['source'][key] != right.metadata['source'][key] for key in keys):
        raise ValueError('N4_MAP_IDENTITY_MISMATCH')
    counts = {key: int(np.count_nonzero(la[key] != ra[key]))
              for key in ('states', 'active', 'evidence_sources')}
    counts['surface_state'] = int(np.count_nonzero(np.asarray(a['state']) != np.asarray(b['state'])))
    za, zb = [np.asarray(rec['surface_z_container'], float) for rec in (a, b)]
    counts['unknown_height'] = int(np.count_nonzero(np.isnan(za) != np.isnan(zb)))
    measured = np.isfinite(za) & np.isfinite(zb)
    error = float(np.max(np.abs(za[measured]-zb[measured]), initial=0.))
    return dict(voxels=la['states'].size, heights=int(measured.sum()), differences=counts,
                max_top_error_m=error, passed=not any(counts.values()) and error <= .0001)


def check_forks(worlds):
    if set(worlds) != set(ACTIONS) or any(len(w['views']) != len(VIEWS) for w in worlds.values()):
        raise ValueError('N4_INCOMPLETE_WORLDS')
    free, blocked = worlds['F3-open'], worlds['F3-blocked']
    if free['views'][0]['content_sha256'] != blocked['views'][0]['content_sha256']:
        raise ValueError('N4_DIFFERENT_HISTORY')
    if (free['next']['accepted'] is not True or free['next']['reason'] is not None
            or blocked['next']['accepted'] is not False or blocked['next']['reason'] != 'edge_occupied_overlap'
            or free['target_cells']['occupied'] != 0 or blocked['target_cells']['occupied'] == 0):
        raise ValueError('N4_FORK_NOT_OBSERVED')
