"""One immutable collision world, refreshed with current joint/source metadata."""
from dataclasses import replace
import hashlib
import json

from luggage_planning.placement_prior.snapshot import build_private_snapshot


class PrivateSceneReuse:
    def __init__(self):
        self.key = self.snapshot = self.scene_fields = None
        self.hits = 0

    def build(self, current, baseline, model_hash, container, *, world_hash,
              collision_margin_m, vertical_collision_margin_m, active_cargo_alias):
        from rclpy.serialization import deserialize_message, serialize_message
        from moveit_msgs.msg import PlanningScene
        from rosidl_runtime_py.convert import message_to_ordereddict
        from luggage_mapping.snapshot import require_surface_volume_binding
        require_surface_volume_binding(current.surface, current.volume)
        source = current.source
        key = (source.producer, source.epoch, source.config_digest, source.geometry_hash,
            source.validity_generation, source.content_sha256, world_hash,
            current.volume.cargo_geometry_json, current.volume.cargo_sensor_free_indices,
            model_hash, container, collision_margin_m, vertical_collision_margin_m, active_cargo_alias)
        if key == self.key:
            # Collision world and ACM stay frozen; measured joint state remains
            # current. Never stamp a cached measurement with a new acquisition.
            scene = deserialize_message(self.snapshot.scene_cdr, PlanningScene)
            scene.robot_state.joint_state = baseline.robot_state.joint_state
            fields = dict(self.scene_fields)
            fields['robot_state'] = dict(fields['robot_state'],
                joint_state=message_to_ordereddict(baseline.robot_state.joint_state))
            snapshot = replace(self.snapshot, map_revision=source.map_revision,
                surface_cdr=current.surface.surface_cdr,
                surface_content_hash=hashlib.sha256(current.surface.record_json).hexdigest(),
                scene_cdr=serialize_message(scene),
                scene_content_hash=hashlib.sha256(json.dumps(fields, sort_keys=True,
                    separators=(',', ':'), allow_nan=False).encode()).hexdigest())
            self.hits += 1
        else:
            snapshot = build_private_snapshot(current.surface, baseline, model_hash, container,
                collision_margin_m=collision_margin_m, volume=current.volume,
                vertical_collision_margin_m=vertical_collision_margin_m, active_cargo_alias=active_cargo_alias)
            self.scene_fields = message_to_ordereddict(deserialize_message(snapshot.scene_cdr, PlanningScene))
            self.key, self.snapshot = key, snapshot
        return snapshot
