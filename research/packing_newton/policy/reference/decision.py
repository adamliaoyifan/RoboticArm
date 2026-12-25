"""One bounded candidate pool through production admission and position ranking."""
import math
from functools import lru_cache

import numpy as np

from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.phases import PLACE_RELEASE_GAP_M
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_solver import REASON_VOLUME_UNKNOWN, REASON_VOLUME_OCCUPIED, REASON_VOLUME_UNVERIFIED
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.joint_operation.hull_boundary_voxels import HullBoundaryVoxels
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.placement_frontier import FrontierRanking
from luggage_planning.joint_operation.position_batches import (
    PositionOptions, layout_order, placement_position_key,
)
from luggage_planning.joint_operation.preparation_search_policy import CanonicalPreparationSearch
from luggage_planning.joint_operation.priority_placement import PriorityRanking
from luggage_planning.joint_operation.search_configuration import SearchConfiguration
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.requests import _placement_surface

from .fixtures import DIMENSIONS, RESOLUTION, SIZE


VOLUME_REASONS = (None, REASON_VOLUME_UNKNOWN, REASON_VOLUME_OCCUPIED, REASON_VOLUME_UNVERIFIED)
WORLD_FROM_CONTAINER = Transform((0., 0., 0.), (0., 0., 0., 1.))  # Synthetic T fixture.


@lru_cache(maxsize=1)
def attachment(padding):
    limits = load_attachment_geometry_policy()
    if limits.planar_padding_m != padding:
        raise ValueError('ATTACHMENT_POLICY_CHANGED')
    return freeze_geometry(DIMENSIONS, (0., 0., DIMENSIONS[2]/2), (1., 0., 0., 0.), limits)


def query_bounds(candidate, volume):
    """KnownFreeVolume's positive-volume, half-open indexing convention."""
    size = (*candidate['footprint'], candidate['size'][2])
    first, stop = [], []
    for centre, width, origin in zip(candidate['center_container'], size, volume.origin):
        lower = (centre - width/2 - origin)/volume.resolution
        upper = (centre + width/2 - origin)/volume.resolution
        first.append(math.floor(lower + 1e-9))
        stop.append(math.ceil(upper - 1e-9))
    return (*first, *stop)


class NominalReplay:
    """Inject only detached settled decisions. Keep both release checks native."""

    def __init__(self, owner, queries, codes, release_gap_m):
        self.owner = owner
        self.codes = {}
        self.lifted = set()
        for query, code in zip(queries, codes, strict=True):
            key = query_bounds(query, owner)
            if not 0 <= code < len(VOLUME_REASONS) or self.codes.setdefault(key, code) != code:
                raise ValueError('INVALID_VOLUME_REPLAY')
            x, y, z = query['center_container']
            lifted = dict(query, center_container=(x, y, z + release_gap_m))
            self.lifted.add(query_bounds(lifted, owner))
        if self.lifted.intersection(self.codes):
            raise ValueError('AMBIGUOUS_VOLUME_REPLAY')

    def __getattr__(self, name):
        return getattr(self.owner, name)

    def __call__(self, candidate):
        key = query_bounds(candidate, self.owner)
        if key in self.lifted:
            return self.owner(candidate)
        if key not in self.codes:
            raise ValueError('UNBOUND_VOLUME_QUERY')
        return VOLUME_REASONS[self.codes[key]]


def rejection_stage(verdict):
    if verdict['accepted']:
        return None
    if verdict['reason'].startswith('release_envelope_'):
        return 'release_envelope'
    if verdict.get('volume_checked'):
        return 'nominal_volume'
    if 'support_model' in verdict:
        return 'support_or_constraints'
    return 'coarse'


def admit(spec, snapshot, slots, replay=None, store=None):
    """Bind each pose to the active lease. No fixture name or expected label enters."""
    if (snapshot.volume.cargo_geometry_json or snapshot.volume.resolution_m != RESOLUTION
            or tuple(spec['inner_size']) != SIZE or spec['resolution_m'] != RESOLUTION
            or tuple(spec['measured_dimensions']) != DIMENSIONS
            or spec['release_gap_m'] != PLACE_RELEASE_GAP_M):
        raise ValueError('UNSUPPORTED_N2_GEOMETRY')
    geometry = attachment(spec['attachment_planar_padding_m'])
    gate = BoundPlacementAdmission(snapshot.surface, snapshot.volume, WORLD_FROM_CONTAINER,
                                   release_gap_m=PLACE_RELEASE_GAP_M, replay_store=store)
    gate.surface = _placement_surface(snapshot.surface)[0]
    nominal = SelectedPoseAdmission(gate.surface, DIMENSIONS, volume_verifier=gate.volume)
    if nominal.cfg['min_support_ratio'] != spec['min_support_ratio']:
        raise ValueError('SUPPORT_THRESHOLD_CHANGED')
    queries = []
    for slot in slots:
        pose = slot.container_from_box
        _, _, z, w = pose.quaternion_xyzw
        queries.append(nominal.candidate(pose.translation, 2*math.atan2(z, w)))
    bounds = [query_bounds(query, gate.volume) for query in queries]
    if replay is None:
        codes = [VOLUME_REASONS.index(gate.volume(q)) for q in queries]
    else:
        codes = replay
        gate.volume = NominalReplay(gate.volume, queries, codes, gate.release_gap_m)
    records = []
    for slot in slots:
        verdict = gate.check(geometry, slot.container_from_box, candidate_id=slot.candidate_id)
        records.append(dict(candidate_id=slot.candidate_id, accepted=verdict['accepted'],
                            first_rejection_stage=rejection_stage(verdict), reason=verdict['reason'],
                            centre_container=verdict['center_container'],
                            yaw_container_rad=verdict['heading_container_rad'],
                            support_ratio=verdict.get('support_ratio'),
                            centre_inside=verdict.get('centre_in_support_polygon'),
                            volume_checked=verdict.get('volume_checked', False),
                            release_centre_container=verdict.get('release_conservative_center_container')))
    return gate, geometry, records, np.asarray(bounds, np.int32), np.asarray(codes, np.int32)


def rank(config, gate, geometry, slots, records, volume):
    """Use the canonical finite-batch selector with one grasp per distinct position."""
    priority = config.placement_policy == 'priority'
    search = CanonicalPreparationSearch(config)
    ranker = (PriorityRanking if priority else FrontierRanking)(DIMENSIONS, gate.surface)
    if priority:
        ranker.allowed_orientation_ids = tuple(o.value for o in config.allowed_orientation_ids)
    else:
        boundary = HullBoundaryVoxels(ranker.hull, volume.origin_container,
                                     volume.resolution_m, volume.dimensions_xyz)
        body = placement_geometry(geometry)
    positions = []
    candidates = []
    for i, (slot, record) in enumerate(zip(slots, records, strict=True)):
        if not search.allows(slot):
            raise ValueError('UNSUPPORTED_N2_ORIENTATION')
        score = None
        if record['accepted']:
            pose = slot.container_from_box
            if priority:
                score, _ = ranker.evaluate(slot, geometry, gate)
            else:
                # Same boundary preference and field order as solution_score.
                key = ranker.solution_key(slot)
                centre, axes = body.at_release(pose.translation, pose.quaternion_xyzw, gate.release_gap_m)
                count = boundary.overlap_count(centre, body.conservative_dimensions_wdh, axes, gate.margin)
                score = (*key[:3], count, *key[3:])
            positions.append(PositionOptions(placement_position_key(pose), score, i,
                                             alternatives=[(slot,)]))
        candidates.append(dict(record, score=score))
    ordered = layout_order(positions, adjacent_regions=not priority,
                           area_tolerance_cells=ranker.layout_area_tolerance_cells)
    order = [row.ranking_id for row in ordered]
    stages = {}
    remaining = candidates
    for stage in ('coarse', 'support_or_constraints', 'nominal_volume', 'release_envelope'):
        remaining = [r for r in remaining if r['first_rejection_stage'] != stage]
        stages[stage] = [r['candidate_id'] for r in remaining]
    return dict(policy=config.placement_policy, search=config.mode, survivors=stages,
                source_sha256=volume.source.content_sha256, candidates=candidates,
                order=order, first=order[0] if order else None)
