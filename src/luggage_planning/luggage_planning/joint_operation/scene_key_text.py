"""Legacy exact_value repr, reusing unchanged collision-object subtrees.

The renderer is deliberately restricted to PlanningScene/PlanningSceneWorld and
CollisionObject. Other fields use the original canonicalizer in full. Cached
subtrees are serialized and byte-compared, so changed geometry never aliases a
reused object ID. This affects CPU work only, not the key preimage.
"""
from .tracked_memory import TrackedOrderedDict

import hashlib
from collections import OrderedDict


def tuple_text(parts):
    parts = tuple(parts)
    return '('+', '.join(parts)+(',' if len(parts)==1 else '')+')'


class SceneKeyText:
    def __init__(self, max_bytes=16*1024*1024):
        self.objects = TrackedOrderedDict()
        self.hits = 0
        self.bytes = 0
        self.max_bytes = max_bytes

    def render(self, value):
        from .search_keys import exact_value
        from moveit_msgs.msg import PlanningScene, PlanningSceneWorld, CollisionObject
        from rclpy.serialization import serialize_message
        if type(value) is CollisionObject:
            raw = serialize_message(value)
            digest = hashlib.sha256(raw).digest()
            cached = self.objects.get(digest)
            if cached is not None and cached[0] == raw:
                self.hits += 1
                self.objects.move_to_end(digest)
                return cached[1]
            text = repr(exact_value(value))
            cost = len(raw)+len(text.encode())
            if cost <= self.max_bytes:
                while self.objects and self.bytes+cost > self.max_bytes:
                    _, removed = self.objects.popitem(last=False)
                    self.bytes -= len(removed[0])+len(removed[1].encode())
                self.objects[digest] = raw, text
                self.bytes += cost
            return text
        if type(value) in (PlanningScene, PlanningSceneWorld):
            fields = tuple_text(tuple_text((repr(name), self.render(getattr(value,name))))
                for name in value.get_fields_and_field_types())
            return tuple_text((repr(type(value).__module__), repr(type(value).__qualname__), fields))
        if isinstance(value, list) and value and type(value[0]) is CollisionObject:
            return tuple_text(self.render(item) for item in value)
        return repr(exact_value(value))
