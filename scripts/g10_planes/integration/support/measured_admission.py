"""Private S3 decisions for the qualified S0 optical fixture, never a motion permit."""
from collections import defaultdict
from dataclasses import asdict
from hashlib import sha256
import math

from g10_planes.elevation.entry_layers import propose_layers
from g10_planes.elevation.support.entry_contact import evaluate_entry_contact
from luggage_description.placement_rotation import PlacementRotation, placement_rotation
from luggage_mapping.surface import freeze
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.held_support import Scenario
from luggage_packing.placement_recheck import recheck_placement
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.place.waypoint_generator import PLACE_RELEASE_GAP_M
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.requests import _placement_surface

from .held_scene import Q_HOLD, known_geometry


class MeasuredAdmission:
    """Own one frozen scene. A changed owner, snapshot or load invalidates the session."""
    def __init__(self, case, snapshot, heights, *, owner, task, bodies, load):
        source = snapshot.source
        if (not owner or not task or not bodies or not load or source.clock_domain != 'ros'
                or not 0 < source.last_integrated_stamp_ns <= 1_000_000_000
                or not heights.current(snapshot, heights.calibration_digest)
                or case.world.surface_cdr != snapshot.surface.surface_cdr
                or case.world.map_revision != source.map_revision
                or case.world.geometry_hash != source.geometry_hash
                or case.world.scene_revision != source.scene_revision):
            raise ValueError('UNBOUND_MEASUREMENT')
        self.case, self.snapshot, self.heights = case, snapshot, heights
        self.bodies, self.load = tuple(bodies), load
        self.owner, self.task, self.revoked = owner, task, False
        self.evidence_hash = sha256(freeze(asdict(heights))).hexdigest()
        self.identity = input_key('controlled-s3', owner, task, case.world.identity, case.name,
            case.wdh, case.tcp_from_box, case.start_tcp, Q_HOLD, source, self.evidence_hash,
            self.bodies, load, PLACE_RELEASE_GAP_M)
        surface, _ = _placement_surface(snapshot.surface)
        self.d2 = SelectedPoseAdmission(surface, case.wdh,
            volume_verifier=KnownFreeVolume(evidence_from_volume(snapshot.volume)),
            geometry=placement_geometry(known_geometry(case.wdh)), release_gap_m=PLACE_RELEASE_GAP_M,
            allow_depth_up=True)
        self.layer_index = propose_layers(snapshot, heights)
        self.catalog = self._patches()

    def _patches(self):
        """Propose measured face and coplanar group centres. Gaps never become support."""
        v = self.snapshot.volume
        x0, y0, z0 = v.origin_container
        step = v.resolution_m
        groups = defaultdict(list)
        for face in self.heights.faces:
            for index in face.indices:
                layer = self.heights.layers[index]
                if not layer.qualified or not layer.instance_id:
                    continue
                plane = math.ceil((layer.z_container-z0)/step-1e-9)
                groups[plane, layer.instance_id].append((layer.x, layer.y))
                groups[plane, None].append((layer.x, layer.y))
        patches = []
        for (height, _), cells in sorted(groups.items(), key=lambda item: -len(item[1])):
            xs, ys = zip(*cells)
            patches.append((x0+(min(xs)+max(xs)+1)*step/2, y0+(min(ys)+max(ys)+1)*step/2,
                            z0+height*step))
        return tuple(dict.fromkeys(patches))

    def targets(self, direction):
        pose, degrees = direction
        if direction == ('auto', None):
            headings = tuple(PlacementRotation(math.radians(yaw), False) for yaw in (0, 90, 180, 270))
        else:
            rotation = PlacementRotation(math.radians(degrees), pose in ('WHD', 'HWD'))
            if rotation.pose_id != pose:
                raise ValueError('DIRECTED_POSE_MISMATCH')
            headings = (rotation,)
        for rotation in headings:
            height = rotation.extents(self.case.wdh)[2]
            for x, y, bottom in self.catalog:
                yield Transform((x,y,bottom+height/2), rotation.quaternion())

    def automatic(self, target, **context):
        if target not in self.targets(('auto', None)):
            raise ValueError('TARGET_OUTSIDE_AUTOMATIC_CATALOG')
        return self.assess(target, **context)

    def manual(self, target, **context):
        result = self.assess(target, **context)
        verdict = self.d2.pose_verdict(target.translation, target.quaternion_xyzw)
        if verdict != result['native']:
            raise ValueError('FIXED_POSE_DISAGREEMENT')
        return result

    def recheck(self, target, prior, **context):
        if self.identity != prior['binding'] or asdict(target) != prior['target']:
            self.revoked = True
            raise ValueError('CHANGED_PLACEMENT')
        result = self.assess(target, **context)
        rot = placement_rotation(target.quaternion_xyzw)
        stale = recheck_placement(self.snapshot.surface.record(), context['snapshot'].surface.record(),
            context['snapshot'].volume, center_container=target.translation,
            box_size=rot.base_size(self.case.wdh), yaw_rad=rot.yaw)
        if result != prior or stale and result['eligible']:
            self.revoked = True
            raise ValueError('CHANGED_PLACEMENT_EVIDENCE')
        return result

    def assess(self, target, *, owner, task, case, snapshot, heights):
        if (self.revoked or owner != self.owner or task != self.task or case != self.case
                or snapshot is not self.snapshot or heights is not self.heights):
            self.revoked = True
            raise ValueError('STALE_MEASURED_REQUEST')
        rot = placement_rotation(target.quaternion_xyzw)
        center = target.translation
        candidate = self.d2.candidate(center, rot.yaw, depth_up=rot.depth_up)
        native = self.d2.explain(candidate)
        bottom = center[2] - rot.extents(case.wdh)[2]/2
        proof = evaluate_entry_contact(snapshot, self.layer_index, heights=heights,
            center_xy_container=center[:2],
            footprint=candidate['footprint'], bottom_z_container=bottom, size_wdh=case.wdh,
            bodies=self.bodies, load=self.load, scenarios=(Scenario(),))
        reasons = list(proof['reasons'])
        if proof['verdict'] != 'proved':
            reasons.append('support_'+proof['verdict'])
        # D2's column-only unknown can be superseded after S2 proved actual contact.
        # Both the body and the translated release volume always need their own evidence.
        if native['reason'] and native['reason'] != 'unknown_above_floor':
            reasons.append(native['reason'])
        volume = {}
        body = self.d2.check_supported_body(candidate, volume)
        if body:
            reasons.append(body)
        return dict(eligible=not reasons, reasons=tuple(dict.fromkeys(reasons)),
                    target=asdict(target), binding=self.identity, native=native, support=proof,
                    volume=volume, motion='not_evaluated', execution_permit=False)
