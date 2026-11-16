"""Concrete grasp admission before native-search budgets, over a pinned map."""
import math

from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.requests import _placement_surface


class BoundPlacementAdmission:
    def __init__(self, surface, volume, world_from_container, *, release_gap_m,
                 obstacle_margin_xyz=(0.,0.,0.)):
        self.confirmed = surface
        self.surface = None
        self.volume = KnownFreeVolume(evidence_from_volume(volume))
        self.container = world_from_container
        self.release_gap_m, self.margin = release_gap_m, obstacle_margin_xyz
        self._geometry_digest, self._admission = None, None

    def check(self, geometry, target):
        if self.surface is None:self.surface, _ = _placement_surface(self.confirmed)
        if geometry.digest()!=self._geometry_digest:
            self._admission = SelectedPoseAdmission(self.surface,geometry.measured_dimensions_wdh,
                volume_verifier=self.volume,geometry=placement_geometry(geometry),
                release_gap_m=self.release_gap_m,obstacle_margin_xyz=self.margin)
            self._geometry_digest=geometry.digest()
        x,y,z,w=target.quaternion_xyzw
        if abs(x)>1e-8 or abs(y)>1e-8:
            return dict(accepted=False,reason='nonhorizontal_placement_target',
                geometry_digest=geometry.digest())
        return self._admission.explain(self._admission.candidate(target.translation,2*math.atan2(z,w)))

    def __call__(self,candidate):
        return self.check(candidate.predicted_attachment,
            self.container.inverse().compose(candidate.world_from_settled_box))
