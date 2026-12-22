"""Concrete grasp admission before native-search budgets, over a pinned map."""
import json
from dataclasses import asdict

from luggage_description.operation_ratios import MIN_SUPPORT_RATIO, checked_ratio
from luggage_packing.continuous_support import CONTINUOUS, NATIVE, support_settings
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_volume_query import KnownFreeVolume, UnknownBlockerProbe, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.requests import _placement_surface
from .admission_replay import AdmissionReplayStore, digest, geometry_record, pose_record


def domain_support(domain, settings, min_support_ratio):
    params = dict(settings, min_support_ratio=min_support_ratio)
    if settings['support_policy'] == CONTINUOUS:
        from luggage_decision_tools.input_geometry import domain_bearing_direction
        params['bearing_direction'] = domain_bearing_direction(
            domain.normal_world, domain.box_quaternion_xyzw, domain.box_wdh,
            max(domain.shape)*domain.cell_size_m)
    return params


class BoundPlacementAdmission:
    """Prepare drafts and their latest-map refresh use the stricter entry check."""

    def __init__(self, surface, volume, world_from_container, *, release_gap_m, min_support_ratio=MIN_SUPPORT_RATIO,
                 support_policy=NATIVE, support_thresholds=None, bearing_direction=None,
                 bearing_policy='prepare', max_combined_release_drop_m=None,
                 obstacle_margin_xyz=(0.,0.,0.), replay_store=None, request_id='', observation_id=''):
        self.min_support_ratio = checked_ratio('min_support_ratio', min_support_ratio)
        self.request_id, self.observation_id = request_id, observation_id
        self.observation_needs = []
        self.post_release_no_extra_views = bool(getattr(volume, 'cargo_geometry_json', ()))
        self.confirmed = surface
        self._volume = volume
        self.surface = None
        self._volume_evidence = evidence_from_volume(volume)
        self.volume = KnownFreeVolume(self._volume_evidence)
        self.container = world_from_container
        self.release_gap_m, self.margin = release_gap_m, obstacle_margin_xyz
        self._geometry_digest, self._admission = None, None
        self._source = asdict(volume.source) if getattr(volume,'source',None) is not None else None
        self._snapshot_sha256 = None
        self._map_revision = None
        self.replay_store = (replay_store if isinstance(replay_store,AdmissionReplayStore) else
            AdmissionReplayStore(replay_store,request_id=request_id) if replay_store is not None else None)

        self.pin_support(support_policy, support_thresholds, bearing_direction, bearing_policy=bearing_policy,
                         max_combined_release_drop_m=max_combined_release_drop_m)

    def pin_support(self, support_policy, support_thresholds=None, bearing_direction=None, *,
                    bearing_policy='prepare', max_combined_release_drop_m=None):
        if self._snapshot_sha256 is not None or getattr(self, 'support_model', None) is not None:
            raise ValueError('SUPPORT_ALREADY_PINNED')
        self.support_params = dict(support_settings(support_policy, support_thresholds),
                                   min_support_ratio=self.min_support_ratio)
        self.bearing_policy = bearing_policy
        self.support_model = None
        if support_policy == CONTINUOUS:
            from luggage_decision_tools.input_geometry import continuous_model
            self.surface, _ = _placement_surface(self.confirmed)
            self.support_model = continuous_model(self.confirmed, self._volume, self.surface, self.volume,
                self.min_support_ratio, self.support_params['support_thresholds'],
                bearing_policy=bearing_policy)
            if max_combined_release_drop_m is not None:
                self.support_params['max_combined_release_drop_m'] = max_combined_release_drop_m
            self.support_params.update(bearing_direction=bearing_direction,
                                       elevation_evidence_digest=self.support_model.digest)

    def for_release(self, gap):
        # Reuse frozen observation evidence, never a verdict for another gap.
        from copy import copy
        admission = copy(self)
        admission.release_gap_m = gap
        admission._geometry_digest = admission._admission = None
        return admission

    def check(self, geometry, target, *, candidate_id=None, branch_id=None):
        if self.surface is None:
            self.surface, _ = _placement_surface(self.confirmed)
        if self._snapshot_sha256 is None:
            confirmed_record = self.confirmed.record()
            snapshot = dict(surface=self.surface, volume=self._volume_evidence,
                confirmed_record=confirmed_record,
                confirmed_record_json=self.confirmed.record_json,
                confirmation_json=self.confirmed.confirmation_json,
                confirmation=json.loads(self.confirmed.confirmation_json),
                surface_identity=self.confirmed.identity, map_source=self._source,
                world_from_container=pose_record(self.container))
            if self.support_model is not None:
                snapshot['support_params'] = self.support_params
                snapshot['bearing_policy'] = self.bearing_policy
            self._snapshot_sha256 = (self.replay_store.put(snapshot) if self.replay_store else digest(snapshot))
            self._map_revision = confirmed_record['map_revision']
        geometry_digest = geometry.digest()
        if geometry_digest!=self._geometry_digest:
            support = self._admission.support if self._admission is not None else self.support_model
            self._admission = SelectedPoseAdmission(self.surface,geometry.measured_dimensions_wdh,
                volume_verifier=self.volume,geometry=placement_geometry(geometry),
                release_gap_m=self.release_gap_m,obstacle_margin_xyz=self.margin,
                params=self.support_params, support_model=support)
            self._geometry_digest=geometry_digest
        detail = self._admission.pose_verdict(target.translation, target.quaternion_xyzw)
        # A first-failure unknown verdict alone cannot authorize observation:
        # a later release-envelope or occupied gate may independently refuse.
        if (detail.get('reason') in ('volume_unknown', 'release_envelope_volume_unknown')
                and not self.post_release_no_extra_views
                and self._source and self.request_id and self.observation_id
                and len(self.observation_needs) < 4):
            probe = UnknownBlockerProbe(self.volume)
            diagnostic = SelectedPoseAdmission(self.surface, geometry.measured_dimensions_wdh,
                volume_verifier=probe, geometry=placement_geometry(geometry),
                release_gap_m=self.release_gap_m, obstacle_margin_xyz=self.margin,
                params=self.support_params, support_model=self._admission.support)
            after = diagnostic.pose_verdict(target.translation, target.quaternion_xyzw)
            if after.get('accepted') and probe.complete and probe.keys:
                from .container_observation import ContainerObservationNeed
                need = ContainerObservationNeed.create(request_id=self.request_id,
                    observation_id=self.observation_id, candidate_id=str(candidate_id or branch_id or ''),
                    geometry_digest=geometry_digest, source=self._source,
                    keys=probe.keys, resolution_m=self.volume.resolution,
                    origin_container=self.volume.origin, dimensions_xyz=self.volume.dimensions)
                if need.need_id not in {item['need_id'] for item in self.observation_needs}:
                    self.observation_needs.append(need.record())
        # Capture inputs even when an early hull/support check bypassed release.
        # Capture exceptions propagate; a successful admission is not proof that
        # its evidence was retained. No geometry is rebuilt from current defaults.
        if self.post_release_no_extra_views:
            detail['observation_recovery_policy'] = 'post_release_no_extra_views'
        detail['admission_inputs'] = dict(geometry_record(geometry,target,self.release_gap_m),
            snapshot_sha256=self._snapshot_sha256, surface_identity=self.confirmed.identity,
            geometry_hash=self.surface['geometry_descriptor']['geometry_hash'],
            map_revision=self._map_revision,
            release_gap_m=self.release_gap_m, obstacle_margin_xyz=list(self.margin),
            solver_params=dict(self._admission.cfg))
        if self.replay_store is not None:
            detail['replay_sha256'] = self.replay_store.record(self._snapshot_sha256,geometry,target,detail,
                candidate_id=candidate_id,branch_id=branch_id)
        return detail

    def __call__(self,candidate):
        return self.check(candidate.predicted_attachment,
            self.container.inverse().compose(candidate.world_from_settled_box),
            branch_id=getattr(candidate,'candidate_id',None))
