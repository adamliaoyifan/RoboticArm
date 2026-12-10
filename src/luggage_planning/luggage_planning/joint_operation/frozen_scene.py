"""Request-owned immutable scene trees; every reader receives a private message.

The cache is keyed by complete immutable wire bytes, never a supplied digest.
Only tuples, bytes and scalars are retained, so session accounting sees every
payload. Context is reset even when preparation raises or is cancelled.
"""
from array import array
from contextvars import ContextVar
from functools import wraps
import hashlib
import struct
from .tracked_memory import TrackedOrderedDict

_CURRENT = ContextVar('joint_operation_frozen_scenes', default=None)


def freeze(value):
    if hasattr(value, 'get_fields_and_field_types'):
        return ('message', type(value), tuple((slot, freeze(getattr(value, slot))) for slot in value.__slots__))
    if isinstance(value, array):
        return ('array', value.typecode, value.tobytes())
    if isinstance(value, list):
        return ('list', tuple(freeze(item) for item in value))
    import numpy as np
    if isinstance(value, np.ndarray):
        return ('numpy', value.dtype.str, value.shape, value.tobytes())
    if type(value) is float:
        return ('float', struct.pack('!d', value))
    return ('scalar', value)


def thaw(value):
    tag = value[0]
    if tag == 'message':
        result = value[1].__new__(value[1])
        for slot, child in value[2]:
            object.__setattr__(result, slot, thaw(child))
        return result
    if tag == 'array':
        result = array(value[1]); result.frombytes(value[2]); return result
    if tag == 'list':
        return [thaw(item) for item in value[1]]
    if tag == 'numpy':
        import numpy as np
        return np.frombuffer(value[3], dtype=value[1]).reshape(value[2]).copy()
    if tag == 'float':
        return struct.unpack('!d', value[1])[0]
    return value[1]


class FrozenScenes:
    def __init__(self):
        self.entries = TrackedOrderedDict()
        self.semantic_objects = TrackedOrderedDict()
        self.objects = TrackedOrderedDict()
        self.semantic_scenes = TrackedOrderedDict()

    def decode(self, raw):
        from moveit_msgs.msg import PlanningScene
        from rclpy.serialization import deserialize_message
        raw = bytes(raw)
        frozen = self.entries.get(raw)
        if frozen is None:
            frozen = self._intern(freeze(deserialize_message(raw, PlanningScene)))
            self.entries[raw] = frozen
            while len(self.entries) > 4:
                self.entries.popitem(last=False)
        else:
            self.entries.move_to_end(raw)
        return thaw(frozen)

    def _intern(self, value):
        # Exact tuple equality includes float bits and array bytes. Share only
        # immutable object subtrees; no mutable ROS object is retained.
        from moveit_msgs.msg import CollisionObject
        if value[0] == 'message':
            if value[1] is CollisionObject:
                old = self.objects.get(value)
                if old is not None:
                    return old
                self.objects[value] = value
                while len(self.objects) > 1024:
                    self.objects.popitem(last=False)
                return value
            return (value[0], value[1], tuple((slot, self._intern(child)) for slot, child in value[2]))
        if value[0] == 'list':
            return ('list', tuple(self._intern(child) for child in value[1]))
        return value

    def semantic(self, raw):
        """Digest only a private immutable tree, with exact subtree equality."""
        raw = bytes(raw)
        old = self.semantic_scenes.get(raw)
        if old is not None:
            return old
        if raw not in self.entries:
            self.decode(raw)
        result = hashlib.sha256(repr(('scene-tree-v1', self._encode(self.entries[raw]))).encode()).hexdigest()
        self.semantic_scenes[raw] = result
        while len(self.semantic_scenes) > 8:
            self.semantic_scenes.popitem(last=False)
        return result

    def _encode(self, frozen):
        from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneWorld
        from .search_keys import exact_value, input_key
        if frozen[0] == 'message':
            cls = frozen[1]
            if cls is CollisionObject:
                cached = self.semantic_objects.get(frozen)
                if cached is None:
                    cached = input_key('collision-object-v1', thaw(frozen))
                    self.semantic_objects[frozen] = cached
                    while len(self.semantic_objects) > 1024:
                        self.semantic_objects.popitem(last=False)
                return ('collision-object-v1', cached)
            if cls in (PlanningScene, PlanningSceneWorld):
                return (cls.__module__, cls.__qualname__, tuple(
                    (slot[1:], self._encode(child)) for slot, child in frozen[2]))
        if (frozen[0] == 'list' and frozen[1]
                and frozen[1][0][0] == 'message' and frozen[1][0][1] is CollisionObject):
            return tuple(self._encode(child) for child in frozen[1])
        return exact_value(thaw(frozen))


def decode_scene(raw):
    owner = _CURRENT.get()
    if owner is not None:
        return owner.decode(raw)
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    return deserialize_message(raw, PlanningScene)


def current_entries():
    owner = _CURRENT.get()
    return (owner.entries, owner.objects, owner.semantic_objects, owner.semantic_scenes) if owner is not None else ()


def request_scenes(function):
    @wraps(function)
    def prepare(*args, **kwargs):
        token = _CURRENT.set(FrozenScenes())
        try:
            return function(*args, **kwargs)
        finally:
            _CURRENT.reset(token)
    return prepare


def scene_semantic(raw):
    owner = _CURRENT.get()
    return owner.semantic(raw) if owner is not None else None
