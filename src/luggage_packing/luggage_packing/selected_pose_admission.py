"""Geometric admission of a selected continuous, container-absolute box pose.

Search grids propose centers. This predicate checks the supplied center without
snapping it, and is also used by the production search query. Volume evidence
must have been bound to the same surface by the caller.
"""
import math

from luggage_packing.placement_solver import (
    _default_params, _resolved_hull_margin, _hull_legal,
    placement_constraint_verdict,
)
from luggage_description.container_geometry import normalize_descriptor
from luggage_description.placement_rotation import (
    PlacementRotation, UnsupportedPlacementFace, placement_rotation,
)
from luggage_packing.horizontal_contact_support import HorizontalContactSupport


class SelectedPoseAdmission:
    def __init__(self, surface, box_size, *, volume_verifier, params=None, placed_aabbs=(),
                 geometry=None, release_gap_m=0., obstacle_margin_xyz=(0.,0.,0.),
                 support_model=None, allow_depth_up=False):
        self.allow_depth_up = allow_depth_up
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
        if support_model is not None and (type(support_model) is not HorizontalContactSupport
                                          or support_model.surface is not surface
                                          or support_model.clearance is not levels):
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

    def candidate(self, center, yaw, *, depth_up=False):
        if depth_up and not self.allow_depth_up:
            raise UnsupportedPlacementFace('depth-up placement requires a manual study')
        center = tuple(map(float, center))
        yaw = float(yaw)
        if (len(center) != 3 or not all(map(math.isfinite, (*center, yaw)))
                or abs(math.remainder(yaw, math.pi/2)) > 1e-6):
            raise ValueError('finite center and directed quarter turn required')
        rotation = PlacementRotation(yaw, depth_up)
        candidate = dict(center_container=center, size=rotation.base_size(self.size),
                         footprint=rotation.extents(self.size)[:2], heading_theta=yaw,
                         box_yaw=yaw, detail={})
        if depth_up:
            candidate.update(depth_up=True, quaternion_xyzw=rotation.quaternion())
        return candidate

    def pose_verdict(self, center, quaternion_xyzw, *, diagnostics=True):
        """Decode a container pose, then run the shared predicate.

        Input quaternions must have unit squared norm within 1e-6.
        Only malformed pose input becomes a refusal. Predicate and evidence
        failures propagate; they must not masquerade as geometric rejection.
        Keep quaternion tilt tolerance separate from candidate's yaw tolerance.
        """
        try:
            quaternion = tuple(map(float, quaternion_xyzw))
            rotation = placement_rotation(quaternion, allow_depth_up=self.allow_depth_up)
            candidate = self.candidate(center, rotation.yaw, depth_up=rotation.depth_up)
            if rotation.depth_up:
                candidate['quaternion_xyzw'] = quaternion
        except UnsupportedPlacementFace:
            return dict(schema='selected_pose_admission_v2', accepted=False,
                        reason='nonhorizontal_placement_target')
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
            nominal_dimensions_wdh=list(self.size),
            heading_container_rad=candidate['heading_theta'],
            resolution_m=float(self.surface['resolution']),
            grid_origin_xy_container=list(self.origin_xy_container),
            grid_origin_source='declared' if 'origin_local' in self.surface else 'legacy_grid_centre',
            min_support_ratio=self.cfg['min_support_ratio'])
        reason = self._check(candidate, detail)
        detail.update(accepted=reason is None, reason=reason)
        return detail

    def _check(self, candidate, detail=None):
        if candidate.get('depth_up') and not self.allow_depth_up:
            return 'nonhorizontal_placement_target'
        cfg = self.cfg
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
        return self.check_supported_body(candidate, detail)

    def check_supported_body(self, candidate, detail):
        """Continue after the hull, clearance and support gates with this pose."""
        if candidate.get('depth_up') and not self.allow_depth_up:
            return 'nonhorizontal_placement_target'
        center, surface, cfg = candidate['center_container'], self.surface, self.cfg
        reason, _ = placement_constraint_verdict(candidate, surface['inner_size'][2],
            placed_aabbs=self.placed, inner_size=surface['inner_size'],
            smallest_size=candidate['size'], hull=self.hull, floor_z=self.hull.floor_z,
            same_layer_clearance_m=cfg.get('same_layer_clearance_m') or 0.,
            support_tol=cfg['support_tol'], corridor_as_ranking=True)
        if reason: return reason
        if self.volume is None: return 'volume_evidence_unavailable'
        if detail is not None:
            detail['volume_checked'] = True
        reason = self.volume(candidate)
        if reason or self.geometry is None:return reason
        from luggage_packing.placement_geometry import box_corners
        from luggage_description.container_geometry import contains_point
        if candidate.get('depth_up'):
            quaternion = candidate['quaternion_xyzw']
        else:
            quaternion = PlacementRotation(candidate['heading_theta']).quaternion()
        center, axes = self.geometry.at_release(center, quaternion, self.release_gap_m)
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
