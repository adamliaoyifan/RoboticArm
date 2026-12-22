"""Geometric admission of a selected continuous, container-absolute box pose.

Search grids propose centers. This predicate checks the supplied center without
snapping it, and is also used by the production search query. Volume evidence
must have been bound to the same surface by the caller.
"""
import math
from dataclasses import asdict
from luggage_packing.continuous_support import CONTINUOUS, NATIVE, ContinuousPlaneContact

from luggage_packing.placement_solver import (
    _default_params, _resolved_hull_margin, _hull_legal,
    placement_constraint_verdict,
)
from luggage_description.container_geometry import normalize_descriptor
from luggage_packing.horizontal_contact_support import HorizontalContactSupport


class SelectedPoseAdmission:
    def __init__(self, surface, box_size, *, volume_verifier, params=None, placed_aabbs=(),
                 geometry=None, release_gap_m=0., obstacle_margin_xyz=(0.,0.,0.),
                 support_model=None, support_policy=None):
        self.surface, self.size = surface, tuple(map(float, box_size))
        if len(self.size) != 3 or min(self.size) <= 0 or not all(map(math.isfinite, self.size)):
            raise ValueError('positive finite box dimensions required')
        self.hull = normalize_descriptor(surface['geometry_descriptor'])
        self.cfg = _default_params()
        self.cfg.update(params or {})
        self.cfg['hull_margin'] = _resolved_hull_margin(self.cfg, surface['resolution'])
        self.volume, self.placed = volume_verifier, tuple(placed_aabbs)
        # Prefix integrals depend on the pinned surface, not the attachment.
        # Footprint, bottom and threshold remain part of each support query.
        levels = getattr(self.volume, 'clearance_levels', None)
        policy = self.cfg.get('support_policy', support_policy or NATIVE)
        if support_policy is not None and support_policy != policy:
            raise ValueError('SUPPORT_POLICY_MISMATCH')
        if policy == CONTINUOUS:
            if (type(support_model) is not ContinuousPlaneContact
                    or not surface.get('elevation_stats_v1')
                    or support_model.digest != surface.get('elevation_evidence_digest')
                    or self.cfg.get('elevation_evidence_digest', support_model.digest) != support_model.digest
                    or self.cfg.get('support_thresholds', asdict(support_model.thresholds))
                    != asdict(support_model.thresholds)
                    or self.cfg['min_support_ratio'] != support_model.min_support_ratio):
                raise ValueError('VERIFIED_ELEVATION_REQUIRED')
            self.cfg.update(support_policy=policy, elevation_evidence_digest=support_model.digest,
                            support_thresholds=asdict(support_model.thresholds))
        elif policy != NATIVE or (support_model is not None and type(support_model) is not HorizontalContactSupport):
            raise ValueError('SAME_SURFACE_SUPPORT_REQUIRED')
        if support_model is not None and (support_model.surface is not surface or support_model.clearance is not levels):
            raise ValueError('SAME_SURFACE_SUPPORT_REQUIRED')
        self.support = support_model if support_model is not None else HorizontalContactSupport(surface, clearance=levels)
        self.origin_xy_container = self.support.origin_xy_container
        if getattr(self.volume, 'observer_source', None):
            if (surface.get('observer_source') != self.volume.observer_source or self.volume.error
                    or self.volume.dimensions[:2] != self.support.shape
                    or self.volume.resolution != self.support.resolution
                    or self.volume.origin != (*self.origin_xy_container, self.hull.floor_z)):
                raise ValueError('CLEARANCE_SNAPSHOT_MISMATCH')
        self.geometry, self.release_gap_m = geometry, release_gap_m
        self.obstacle_margin_xyz = tuple(obstacle_margin_xyz)
        if geometry is not None and geometry.measured_dimensions_wdh != self.size:
            raise ValueError('ATTACHMENT_GEOMETRY_BINDING_MISMATCH')

    def candidate(self, center, yaw):
        center = tuple(map(float, center))
        yaw = float(yaw)
        if (len(center) != 3 or not all(map(math.isfinite, (*center, yaw)))
                or abs(math.remainder(yaw, math.pi/2)) > 1e-6):
            raise ValueError('finite center and directed quarter turn required')
        rotated = round(yaw/(math.pi/2)) % 2
        footprint = self.size[:2][::-1] if rotated else self.size[:2]
        return dict(center_container=center, size=self.size, footprint=footprint,
                    heading_theta=yaw, box_yaw=yaw, detail={})

    def pose_verdict(self, center, quaternion_xyzw, *, diagnostics=True):
        """Decode a container pose, then run the shared predicate.

        Input quaternions must have unit squared norm within 1e-6.
        Only malformed pose input becomes a refusal. Predicate and evidence
        failures propagate; they must not masquerade as geometric rejection.
        Keep quaternion tilt tolerance separate from candidate's yaw tolerance.
        """
        try:
            x, y, z, w = map(float, quaternion_xyzw)
            if not all(map(math.isfinite, (x, y, z, w))):
                raise ValueError('finite quaternion required')
            if abs(x*x + y*y + z*z + w*w - 1.0) > 1e-6:
                raise ValueError('unit quaternion required')
            if abs(x) > 1e-8 or abs(y) > 1e-8:
                return dict(schema='selected_pose_admission_v2', accepted=False,
                            reason='nonhorizontal_placement_target')
            candidate = self.candidate(center, 2*math.atan2(z, w))
        except (ValueError, TypeError) as error:
            return dict(schema='selected_pose_admission_v2', accepted=False,
                        reason='invalid_placement_target', error_type=type(error).__name__)
        if diagnostics:
            return self.explain(candidate)
        reason = self(candidate)
        return dict(schema='selected_pose_admission_v2', accepted=reason is None, reason=reason)

    def __call__(self, candidate):
        return self._check(candidate)

    def explain(self, candidate):
        """Bounded diagnostics from the same checks; missing fields were not reached.

        Heights and coordinates explicitly state their datum. No grid arrays or
        observations are copied; the caller retains the authoritative snapshot.
        """
        detail = dict(schema='selected_pose_admission_v2',
            center_container=list(candidate['center_container']),
            nominal_dimensions_wdh=list(candidate['size']),
            heading_container_rad=candidate['heading_theta'],
            resolution_m=float(self.surface['resolution']),
            grid_origin_xy_container=list(self.origin_xy_container),
            grid_origin_source='declared' if 'origin_local' in self.surface else 'legacy_grid_centre',
            min_support_ratio=self.cfg['min_support_ratio'])
        reason = self._check(candidate, detail)
        detail.update(accepted=reason is None, reason=reason)
        return detail

    def _check(self, candidate, detail=None):
        cfg, surface = self.cfg, self.surface
        center = candidate['center_container']
        footprint, height = candidate['footprint'], candidate['size'][2]
        bottom = center[2] - height/2 - self.hull.floor_z
        if detail is not None:
            detail['bottom_z_floor_relative_container_m'] = bottom
        if not _hull_legal(center, footprint, height, self.hull, cfg['hull_margin'])[0]:
            return 'outside_hull'
        if self.hull.ceiling_z - (center[2]+height/2) < cfg['clearance_margin'] - 1e-9:
            return 'insufficient_clearance'
        support = self.support.evaluate(center[:2], footprint, bottom, cfg['min_support_ratio'])
        if detail is not None:
            detail.update({key: value for key, value in support.items() if key != 'reason'})
        if support['reason']:
            return support['reason']
        if self.cfg.get('support_policy') == CONTINUOUS:
            reason = self.support.direction_verdict(support, candidate['heading_theta'], cfg.get('bearing_direction'))
            if reason:
                return reason
            cap = cfg.get('max_combined_release_drop_m')
            high = support['predicted_settlement_interval_m'][1]
            if cap is not None and high > 0:
                from _luggage_box_overlap import combined_release_drop_allowed
                if not combined_release_drop_allowed(high, self.release_gap_m, cap):
                    return 'combined_release_drop_exceeded'
        reason, _ = placement_constraint_verdict(candidate, surface['inner_size'][2],
            placed_aabbs=self.placed, inner_size=surface['inner_size'],
            smallest_size=self.size, hull=self.hull, floor_z=self.hull.floor_z,
            same_layer_clearance_m=cfg.get('same_layer_clearance_m') or 0.,
            support_tol=cfg['support_tol'], corridor_as_ranking=True)
        if reason: return reason
        if self.volume is None: return 'volume_evidence_unavailable'
        if detail is not None:
            detail['volume_checked'] = True
        reason = self.volume(candidate)
        if reason:
            return reason
        if self.release_gap_m:
            lifted = (*center[:2], center[2] + self.release_gap_m)
            reason = self.volume(dict(candidate, center_container=lifted))
            if reason:
                return 'release_envelope_'+reason
        if self.geometry is None:
            return None
        from luggage_packing.placement_geometry import box_corners
        from luggage_description.container_geometry import contains_point
        yaw = candidate['heading_theta']
        center, axes = self.geometry.at_release(center,
            (0.,0.,math.sin(yaw/2),math.cos(yaw/2)),self.release_gap_m)
        if detail is not None:
            detail.update(geometry_digest=self.geometry.geometry_digest,
                release_conservative_center_container=center.tolist(),
                conservative_dimensions_wdh=list(self.geometry.conservative_dimensions_wdh),
                release_gap_m=self.release_gap_m)
        if not all(contains_point(self.hull,p) for p in box_corners(center,
                self.geometry.conservative_dimensions_wdh,axes)):
            return 'release_envelope_outside_hull'
        reason = self.volume.oriented_box(center,self.geometry.conservative_dimensions_wdh,axes,
            obstacle_margin_xyz=self.obstacle_margin_xyz)
        return 'release_envelope_'+reason if reason else None
