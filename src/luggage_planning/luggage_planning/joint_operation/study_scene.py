"""Explicit, read-only study session. No registration, application or execution ports."""
from copy import copy
from dataclasses import dataclass, replace
import hashlib
import json
import math

from luggage_description.placement_rotation import PlacementRotation
from luggage_mapping.snapshot import MapSnapshot, MapVolume, require_surface_volume_binding
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX, build_private_snapshot
from luggage_planning.placement_prior.volume import DEFAULT_CONSERVATIVE_Z_SLIT_M
from .frozen_scene import decode_scene, encode_scene, freeze
from .scenes import PHASES, build_operation_scenes
from .search_keys import input_key
from .study_scene_map import audit_scene, budget_failure


@dataclass(frozen=True)
class StudySceneIdentity:
    owner_id: str
    source: OperationMapSource
    evidence_sha256: str
    envelope_height_m: float
    slit_m: float = DEFAULT_CONSERVATIVE_Z_SLIT_M
    envelope_version: int = 1

    @classmethod
    def pin(cls, current: MapSnapshot, owner_id, height):
        if type(owner_id) is not str or not owner_id.strip():
            raise ValueError('STUDY_MAP_OWNER_REQUIRED')
        if type(height) not in (float, int) or not math.isfinite(height) or height <= 0:
            raise ValueError('invalid measured height')
        volume, surface = current.volume, current.surface
        if (type(current) is not MapSnapshot or type(current.source) is not OperationMapSource
                or type(volume) is not MapVolume or type(surface) is not ConfirmedSurface
                or current.source != volume.source):
            raise ValueError('MAP_SURFACE_VOLUME_SOURCE_MISMATCH')
        require_surface_volume_binding(surface, volume)
        blobs = (surface.record_json, surface.confirmation_json, surface.surface_cdr,
                 volume.states, volume.evidence_sources)
        metadata = (volume.origin_container, volume.dimensions_xyz,
                    volume.cargo_geometry_json, volume.cargo_sensor_free_indices)
        if (any(type(value) is not bytes for value in blobs)
                or any(type(value) is not tuple for value in (*metadata, volume.active))):
            raise ValueError('IMMUTABLE_STUDY_EVIDENCE_REQUIRED')
        hashes = tuple(hashlib.sha256(blob).digest() for blob in (*blobs, bytes(volume.active)))
        digest = input_key('study-map-evidence-v1', volume.resolution_m, metadata, hashes)
        return cls(owner_id, current.source, digest, float(height))


def _baseline_keys(baseline, map_key, alias):
    """Freeze every ROS field, separating only measured joint samples.

    Use typed fields, independent of CDR padding. Shallow copies isolate the
    temporary sample removal while retaining names, frames, ACM and meshes.
    """
    world = copy(baseline)
    world.robot_state = copy(baseline.robot_state)
    joints = baseline.robot_state.joint_state
    world.robot_state.joint_state = type(joints)(name=list(joints.name))
    world.robot_state.joint_state.header.frame_id = joints.header.frame_id
    digest = hashlib.sha256(freeze(world)).digest()
    world_key = input_key('study-world-v1', map_key, digest, alias)
    return world_key, input_key('study-baseline-v1', world_key, joints)


class StudySceneProvider:
    """One pinned request, one immutable private scene and its last phase overlay.

    Current must be the captured map, including acquisition and confirmation.
    Seeing another map ends the session even if an old map is later resubmitted.
    Stage names are diagnostic only. Full baseline fields and phase arguments,
    including joints, tool and attachment geometry, determine reuse.
    """

    def __init__(self, current: MapSnapshot, *, owner_id, envelope_height_m, owned_pickup_id=None, depth_up=False):
        self._identity = StudySceneIdentity.pin(current, owner_id, envelope_height_m)
        self._current = current
        self._owned_pickup_id = owned_pickup_id
        self._depth_up = depth_up
        self.events = []
        self._builds = 0
        self._clear()

    @property
    def identity(self):
        return self._identity

    @property
    def envelope(self):
        return self._envelope

    def _clear(self):
        self._world_key = self._base_key = self._overlay_key = None
        self._world_ids = frozenset()
        self._snapshot = self._phases = self._envelope = None
        self._report = {}

    def _record(self, stage, reason, *, hit=False, **fields):
        self.events.append(dict(self._report, stage=stage, reason=reason, hit=hit,
                                owner_id=self.identity.owner_id,
                                builds=self._builds, rebuilds=max(0, self._builds - 1), **fields))

    def _check(self, current, owner_id, stage):
        if self._current is None or owner_id != self.identity.owner_id or current != self._current:
            self._record(stage, 'STUDY_MAP_CHANGED')
            self._clear()
            self._current = None
            raise ValueError('STUDY_MAP_CHANGED')

    def build(self, current, baseline, model_hash, container, *, owner_id, collision_margin_m=0.,
              vertical_collision_margin_m=None, active_cargo_alias=None, stage='initial'):
        """Create or reuse the exact private scene, never refresh a stale copy."""
        self._check(current, owner_id, stage)
        vertical = (collision_margin_m if vertical_collision_margin_m is None
                    else vertical_collision_margin_m)
        margins = (collision_margin_m, collision_margin_m, vertical)
        try:
            if type(container) is not Transform or baseline.is_diff or baseline.robot_state.is_diff:
                raise ValueError('FULL_OPERATION_SCENE_REQUIRED')
            map_key = input_key('study-map-v1', self.identity, model_hash, container.translation,
                                container.quaternion_xyzw, margins)
            world_key, base_key = _baseline_keys(baseline, map_key, active_cargo_alias)
            if base_key == self._base_key:
                self._record(stage, 'same_key', hit=True)
                return self._snapshot

            if world_key == self._world_key:
                # Match build_private_snapshot's canonical field hash on every
                # refresh. CDR may include padding unrelated to the scene.
                from rosidl_runtime_py.convert import message_to_ordereddict
                self._overlay_key = self._phases = None
                scene = decode_scene(self._snapshot.scene_cdr)
                scene.robot_state.joint_state = baseline.robot_state.joint_state
                canonical = json.dumps(message_to_ordereddict(scene), sort_keys=True,
                                       separators=(',', ':'), allow_nan=False).encode()
                self._snapshot = replace(self._snapshot, scene_cdr=encode_scene(scene),
                                         scene_content_hash=hashlib.sha256(canonical).hexdigest())
                self._base_key = base_key
                self._report.update(phase_key=base_key, scene_sha256=self._snapshot.scene_content_hash)
                self._record(stage, 'joint_samples_changed')
                return self._snapshot

            reason = 'cold' if self._base_key is None else 'base_key_changed'
            self._clear()
            self._report.update(map_key=map_key, phase_key=base_key)
            report = {}
            snapshot = build_private_snapshot(
                current.surface, baseline, model_hash, container, volume=current.volume,
                collision_margin_m=collision_margin_m, vertical_collision_margin_m=vertical,
                active_cargo_alias=active_cargo_alias, envelope_height_m=self.identity.envelope_height_m,
                scene_report=report)
            self._report.update(report)
            self._envelope = audit_scene(current, self._report)
            self._world_ids = frozenset(obj.id for obj in baseline.world.collision_objects)
        except Exception as error:
            if str(error) == 'private obstacle budget exceeded':
                counts = budget_failure(current, self.identity.envelope_height_m)
                self._record(stage, str(error), **counts)
                self._clear()
                raise ValueError(f"{error}: {counts['path']} {counts['boxes']} > {counts['limit']}") from error
            self._record(stage, str(error))
            self._clear()
            raise
        self._builds += 1
        self._world_key, self._base_key, self._snapshot = world_key, base_key, snapshot
        self._record(stage, reason)
        return snapshot

    def phases(self, current, *, owner_id, pickup_object_id, geometry, world_from_pick_box,
               world_from_settled_box, stage='operation'):
        """Apply the standard world/attached/settled payload and tool ACM policy."""
        self._check(current, owner_id, stage)
        if self._snapshot is None:
            raise ValueError('STUDY_BASELINE_REQUIRED')
        arguments = dict(pickup_object_id=pickup_object_id, geometry=geometry,
                         world_from_pick_box=world_from_pick_box,
                         world_from_settled_box=world_from_settled_box)
        try:
            if not isinstance(pickup_object_id, str) or pickup_object_id.startswith(COLUMN_PREFIX):
                raise ValueError('INVALID_STUDY_PAYLOAD_ID')
            if ((self._owned_pickup_id is not None or pickup_object_id in self._world_ids)
                    and pickup_object_id != self._owned_pickup_id):
                raise ValueError('STUDY_PAYLOAD_NOT_OWNED')
            rotation = PlacementRotation(0., self._depth_up)
            if rotation.base_size(geometry.measured_dimensions_wdh)[2] != self.identity.envelope_height_m:
                raise ValueError('STUDY_PAYLOAD_HEIGHT_MISMATCH')
            key = input_key('study-overlay-v1', self._base_key, arguments)
            hit = key == self._overlay_key
            if not hit:
                self._overlay_key = self._phases = None
                self._phases = build_operation_scenes(self._snapshot, **arguments)
                self._overlay_key = key
        except Exception as error:
            self._overlay_key = self._phases = None
            self._record(stage, str(error))
            raise
        for phase in PHASES:
            self._record(stage, 'same_key' if hit else 'overlay_changed', hit=hit, phase=phase,
                         phase_key=input_key('study-phase-v1', key, phase),
                         scene_sha256=self._phases.for_phase(phase).scene_content_hash)
        return self._phases
