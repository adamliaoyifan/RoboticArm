"""Unqualified geometric search guides; never map snapshots or certificates."""
from dataclasses import dataclass
import hashlib


@dataclass(frozen=True)
class OccupancyGuide:
    original_identity: tuple
    model_hash: str
    scene_cdr: bytes
    omitted_object_ids: tuple

    @property
    def identity(self):
        return ('OCCUPANCY_GUIDE_ONLY', self.original_identity,
                hashlib.sha256(self.scene_cdr).hexdigest())


def build_occupancy_guide(snapshot):
    """Omit only generated OCC primitives, keeping every other scene field.

    Deserialization creates a private object. The source Snapshot and its atomic
    map/scene contract remain unchanged. This separate type deliberately lacks
    map evidence; its paths must be checked in the original full scene.
    """
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX
    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    if scene.is_diff:
        raise ValueError('GUIDE_REQUIRES_FULL_SCENE')
    omitted = tuple(obj.id for obj in scene.world.collision_objects
                    if obj.id.startswith(COLUMN_PREFIX))
    if not omitted:
        return None
    scene.world.collision_objects = [obj for obj in scene.world.collision_objects
                                     if not obj.id.startswith(COLUMN_PREFIX)]
    return OccupancyGuide(snapshot.identity, snapshot.model_hash,
                          serialize_message(scene), omitted)
