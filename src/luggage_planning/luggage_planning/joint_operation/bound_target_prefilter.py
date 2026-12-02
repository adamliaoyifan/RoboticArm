"""Reject proven bound-target collisions before three phase scenes are built."""
import hashlib
import json
from types import SimpleNamespace

from luggage_planning.joint_operation.scenes import _pose, _reset_payload_contacts
from luggage_planning.joint_operation.target_geometry_prefilter import (
    LOCAL_PAYLOAD_ID, TargetSceneIndex, prefilter_place_targets,
)
from luggage_planning.placement_prior.contracts import Transform


class BoundTargetPrefilter:
    def __init__(self, snapshot, pickup_object_id, *, recorder=None):
        from moveit_msgs.msg import PlanningScene
        from rclpy.serialization import deserialize_message
        scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
        if scene.is_diff or scene.robot_state.is_diff or scene.robot_state.attached_collision_objects:
            raise ValueError('FULL_UNLOADED_BOUND_PREFILTER_SCENE_REQUIRED')
        if any(obj.id == LOCAL_PAYLOAD_ID for obj in scene.world.collision_objects):
            raise ValueError('native local payload identity conflicts with a world obstacle')
        scene.world.collision_objects = [obj for obj in scene.world.collision_objects
                                         if obj.id != pickup_object_id]
        # Match the materialized pick scene followed by build_local_query.
        _reset_payload_contacts(scene, pickup_object_id)
        _reset_payload_contacts(scene, LOCAL_PAYLOAD_ID)
        self.index = TargetSceneIndex(scene)
        self.scene_flags = SimpleNamespace(is_diff=False, robot_state=SimpleNamespace(
            is_diff=False, attached_collision_objects=()))
        self.recorder, self.recorded_scene = recorder, False
        self.snapshot, self.pickup_object_id = snapshot, pickup_object_id
        self.scene_digest = hashlib.sha256(snapshot.scene_cdr).hexdigest()

    def __call__(self, bound):
        geometry = bound.predicted_attachment
        envelope = geometry.conservative
        xyz, quat = geometry.conservative_pose_at_box(
            bound.world_from_release_box.translation, bound.world_from_release_box.quaternion_xyzw)
        release = Transform(xyz, quat)
        box_from_tcp = Transform(envelope.t_tcp_box_translation,
                                 envelope.t_tcp_box_quaternion_xyzw).inverse()
        query = SimpleNamespace(scene=self.scene_flags, box_wdh=envelope.dimensions_wdh,
            box_from_tcp=_pose(box_from_tcp), place_box_world=_pose(release),
            place_entry_world=_pose(bound.place_entry))
        result = prefilter_place_targets(query, scene_index=self.index)
        if self.recorder:
            if not self.recorded_scene:
                self.recorder('bound_prefilter_scene', self.snapshot.scene_cdr)
                self.recorded_scene = True
            # Unique scene once; every rejected or accepted binding retains the
            # exact checker inputs and classification needed for replay.
            self.recorder('bound_prefilter', json.dumps(dict(
                candidate_id=bound.candidate_id, scene_sha256=self.scene_digest,
                pickup_object_id=self.pickup_object_id, box_wdh=envelope.dimensions_wdh,
                box_from_tcp=(box_from_tcp.translation, box_from_tcp.quaternion_xyzw),
                place_box_world=(release.translation, release.quaternion_xyzw),
                place_entry_world=(bound.place_entry.translation, bound.place_entry.quaternion_xyzw),
                result=result.record()), separators=(',', ':')).encode())
        return result
