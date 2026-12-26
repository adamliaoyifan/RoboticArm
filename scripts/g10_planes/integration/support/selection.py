"""Read-only held-box placement proposals on one D2 observation snapshot."""
from hashlib import sha256
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_description.payload_geometry.phases import PLACE_RELEASE_GAP_M
from luggage_description.placement_rotation import PlacementRotation
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.placement_surface import _check_geometry
from luggage_mapping.snapshot import bound_surface_record
from luggage_mapping.surface import freeze
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_geometry import PlacementGeometry
from luggage_packing.placement_query import DIRECTED_PLACEMENT_YAWS, placement_query
from luggage_packing.placement_solver import retain_directed_candidates
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.ranking import rank_payload_clearance
from luggage_planning.placement_prior.requests import _placement_surface


EMPTY_INNER = (1.2, 1.2, 1.)


def write_empty_config(directory, inner=EMPTY_INNER, floor=0., pitch=.02):
    """Provide identical bytes to the native private observer and Python reader."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    geometry, observer = directory / 'geometry.yaml', directory / 'observer.yaml'
    descriptor = freeze(cuboid_from_inner_size(inner, floor_z=floor).descriptor())
    geometry.write_text(yaml.safe_dump(dict(
        schema='uld_geometry_export_v1', descriptor_json=descriptor.decode(),
        descriptor_sha256=sha256(descriptor).hexdigest())))
    observer.write_text(yaml.safe_dump(dict(
        resolution_m=pitch, depth_z_min_m=.01, depth_z_max_m=6., clock_domain='ros')))
    return geometry, observer


def empty_config(inner=EMPTY_INNER, floor=0., pitch=.02):
    with TemporaryDirectory() as directory:
        return ObserverConfiguration.load(*write_empty_config(directory, inner, floor, pitch))


def empty_map(inner=EMPTY_INNER, floor=0., pitch=.02):
    """Declare a new controlled cuboid empty without asserting any sensor hits."""
    config = empty_config(inner, floor, pitch)
    nx, ny, _ = config.dimensions_xyz
    # Match UldDomain::active at partial edge cells. Storage is z,y,x.
    valid_x, valid_y, valid_z = [
        (np.arange(count) + .5) * pitch <= extent + 1e-9
        for count, extent in zip(config.dimensions_xyz, inner)]
    active = valid_z[:, None, None] & valid_y[None, :, None] & valid_x[None, None, :]
    counts = active.sum(axis=0)
    columns = [dict(x=x, y=y, active_count=int(counts[y, x]), known_count=int(counts[y, x]),
                    has_occupied=False, top_z=0.) for y in range(ny) for x in range(nx)]
    identity = dict(epoch=2, map_revision=1, observed_revision=0, last_integrated_stamp_ns=0,
                    geometry_hash=config.descriptor()['geometry_hash'], config_digest=config.config_digest,
                    clock_domain='ros', initialization_id='held-s0-initial',
                    declared_by='offline-fixture', initialization_stamp_ns=1)
    # Observer wire: free=1, inactive=3, declared_free provenance=2.
    return assemble_snapshot(config, identity, 2, columns,
        np.where(active, 1, 3).astype('uint8').tobytes(),
        evidence_sources=np.where(active, 2, 0).astype('uint8').tobytes(),
        scene_revision='held-empty-s0', request_id='held-initial')


def _grid(pose_id, yaw_deg):
    if pose_id == 'auto' and yaw_deg is None:
        return False, DIRECTED_PLACEMENT_YAWS
    if yaw_deg not in (0, 90, 180, 270):
        raise ValueError('DIRECTED_HEADING_REQUIRED')
    rotation = PlacementRotation(math.radians(yaw_deg), pose_id in ('WHD', 'HWD'))
    if rotation.pose_id != pose_id:
        raise ValueError('PLACEMENT_HEADING_MISMATCH')
    return rotation.depth_up, (rotation.yaw,)


def _shortlist(rows, limit, wdh, volume):
    """Apply the same clearance hints and directed retention as D2 enumerate_placements."""
    hints = {}

    def remember(key, outside, blocked):
        hints[key] = outside, blocked

    ranked = rank_payload_clearance(rows, wdh, volume, .05, preserve_packing_order=True,
                                    on_hint=remember)
    return retain_directed_candidates(ranked, limit, clearance_hints=hints)


def select(snapshot, wdh, *, pose_id, yaw_deg, limit=8, diagnostics=None,
           release_gap_m=PLACE_RELEASE_GAP_M, geometry=None, on_candidates=None):
    """Return settled T_container_box poses. Automatic selection is upright only.

    The grid searches the bearing face. Recheck the resulting directed poses
    with original WDH and the held geometry before offering them to motion.
    """
    depth_up, headings = _grid(pose_id, yaw_deg)
    if type(limit) is not int or limit < 1:
        raise ValueError('POSITIVE_SLOT_LIMIT_REQUIRED')
    if not math.isfinite(release_gap_m) or release_gap_m < 0:
        raise ValueError('NONNEGATIVE_RELEASE_GAP_REQUIRED')
    if snapshot.source != snapshot.volume.source:
        raise ValueError('MAP_SOURCE_MISMATCH')
    record = bound_surface_record(snapshot.surface, snapshot.volume)
    _check_geometry(snapshot.volume, snapshot.source, record)
    surface, _ = _placement_surface(snapshot.surface)
    verifier = KnownFreeVolume(evidence_from_volume(snapshot.volume))
    wdh = tuple(map(float, wdh))
    # Known rigid dimensions are the exact envelope in a geometry-only request.
    envelope = (placement_geometry(geometry) if geometry is not None else
                PlacementGeometry(wdh, wdh, (0., 0., 0.), np.eye(3),
                                  sha256(freeze(dict(exact_wdh=wdh))).hexdigest()))
    admission = SelectedPoseAdmission(surface, wdh, volume_verifier=verifier,
        geometry=envelope, release_gap_m=release_gap_m, allow_depth_up=depth_up)
    grid_size = PlacementRotation(0., depth_up).base_size(wdh)
    # The D2 histogram only counts retained rejections. Keep all first
    # reasons while preserving the production feasible pool and ranking.
    cells = surface['nx'] * surface['ny']
    query = placement_query(surface, grid_size, allowed_yaws=headings, volume_verifier=verifier,
                            params={'keep_rejected': cells * len(headings)})
    feasible = [row for row in query['candidates'] if row['feasible']]
    for row in feasible:
        row['depth_up'] = depth_up
    accepted, checks = [], []
    if feasible:
        for row in _shortlist(feasible, limit, wdh, snapshot.volume):
            rotation = PlacementRotation(row['heading_theta'], depth_up)
            pose = Transform(row['center_container'], rotation.quaternion())
            verdict = admission.pose_verdict(pose.translation, pose.quaternion_xyzw)
            checks.append(dict(verdict, candidate_id=row['candidate_id'],
                               quaternion_xyzw_container=pose.quaternion_xyzw))
            if verdict['accepted']:
                accepted.append(pose)
    if on_candidates is not None:
        on_candidates(query['candidates'])
    if diagnostics is not None:
        rejected = (row for row in query['candidates'] if not row['feasible'])
        best = max(rejected, key=lambda r: r['detail']['support'].get('support_ratio', 0.), default=None)
        diagnostics.update(
            reason=None if accepted else (query['reason_code'] or checks[0]['reason']),
            enumerated=query['candidates_enumerated'], feasible_retained=len(feasible),
            reject_histogram=query['reject_histogram'], checks=checks,
            best_rejected=None if best is None else dict(
                center_container=best['center_container'], heading_rad=best['heading_theta'],
                reason=best['reason'], support=best['detail']['support']))
    return accepted
