"""Concrete grasp admission before native-search budgets, over a pinned map."""
import json
from dataclasses import asdict

from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.requests import _placement_surface
from .admission_replay import AdmissionReplayStore, digest, geometry_record, pose_record


class BoundPlacementAdmission:
    def __init__(self, surface, volume, world_from_container, *, release_gap_m,
                 obstacle_margin_xyz=(0.,0.,0.), replay_store=None, request_id=''):
        self.confirmed = surface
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
            self._snapshot_sha256 = (self.replay_store.put(snapshot) if self.replay_store else digest(snapshot))
            self._map_revision = confirmed_record['map_revision']
        geometry_digest = geometry.digest()
        if geometry_digest!=self._geometry_digest:
            support = self._admission.support if self._admission is not None else None
            self._admission = SelectedPoseAdmission(self.surface,geometry.measured_dimensions_wdh,
                volume_verifier=self.volume,geometry=placement_geometry(geometry),
                release_gap_m=self.release_gap_m,obstacle_margin_xyz=self.margin,
                support_model=support)
            self._geometry_digest=geometry_digest
        detail = self._admission.pose_verdict(target.translation, target.quaternion_xyzw)
        # Capture inputs even when an early hull/support check bypassed release.
        # Capture exceptions propagate; a successful admission is not proof that
        # its evidence was retained. No geometry is rebuilt from current defaults.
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
