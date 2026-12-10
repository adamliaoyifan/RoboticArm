"""Bounded semantic subtree identities for immutable checker inputs.

A serialized collision object is byte-compared before reusing its digest. CDR
padding can cause a miss, never a different semantic result. No ROS message or
expanded Python field tree survives a lookup. Array order, signed floating
values, metadata and every checker field retain the existing exact semantics.
"""
import hashlib
from .tracked_memory import TrackedOrderedDict


class SceneIdentity:
    def __init__(self, max_bytes=16*1024*1024):
        self.objects = TrackedOrderedDict()
        self.max_bytes = max_bytes
        self.bytes = self.hits = 0

    def _encode(self, value):
        from moveit_msgs.msg import PlanningScene, PlanningSceneWorld, CollisionObject
        from rclpy.serialization import serialize_message
        from .search_keys import exact_value, input_key
        if type(value) is CollisionObject:
            raw = serialize_message(value)
            key = hashlib.sha256(raw).digest()
            cached = self.objects.get(key)
            if cached is not None and cached[0] == raw:
                self.hits += 1
                self.objects.move_to_end(key)
                return ('collision-object-v1', cached[1])
            semantic = input_key('collision-object-v1', value)
            cost = len(raw)+len(semantic)
            if cost <= self.max_bytes:
                # Replacement on a raw-hash collision still compares the bytes.
                previous = self.objects.pop(key, None)
                if previous is not None: self.bytes -= len(previous[0])+len(previous[1])
                while self.objects and self.bytes+cost > self.max_bytes:
                    _, old = self.objects.popitem(last=False)
                    self.bytes -= len(old[0])+len(old[1])
                self.objects[key] = (raw, semantic)
                self.bytes += cost
            return ('collision-object-v1', semantic)
        if type(value) in (PlanningScene, PlanningSceneWorld):
            return (type(value).__module__, type(value).__qualname__,
                tuple((name, self._encode(getattr(value,name))) for name in value.get_fields_and_field_types()))
        if isinstance(value, list) and value and type(value[0]) is CollisionObject:
            return tuple(self._encode(item) for item in value)
        return exact_value(value)

    def digest(self, scene):
        return hashlib.sha256(repr(('scene-tree-v1', self._encode(scene))).encode()).hexdigest()
