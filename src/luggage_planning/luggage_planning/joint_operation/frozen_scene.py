"""Request-owned scene images with complete-byte keys and isolated readers.

Images are produced and consumed only in process from typed ROS messages. They
are never accepted from wire or archive inputs. Compact byte payloads keep the
existing session accounting from indexing millions of temporary field tuples.
All retained images and semantic keys remain reachable from the session roots.
"""
from array import array
from contextvars import ContextVar
from functools import wraps
import hashlib
import pickle
import zlib

import numpy as np

from .tracked_memory import TrackedOrderedDict

_CURRENT = ContextVar('joint_operation_frozen_scenes', default=None)


def _field_tree(value):
    # Most leaves are scalar ROS fields. Avoid reflection and type discovery
    # for each element of large ACM rows and mesh coordinate arrays.
    if type(value) in (float, int, bool, str, bytes, type(None)):
        return value
    if hasattr(value, 'get_fields_and_field_types'):
        return (type(value), *(_field_tree(getattr(value, slot)) for slot in value.__slots__))
    if isinstance(value, array):
        return (array, value.typecode, value.tobytes())
    if isinstance(value, np.ndarray):
        return (np.ndarray, value.dtype.str, value.shape, value.tobytes())
    if isinstance(value, list):
        return tuple(_field_tree(item) for item in value)
    return value


def _message(tree):
    if type(tree) is not tuple:
        return tree
    if tree and isinstance(tree[0], type):
        cls = tree[0]
        if cls is array:
            result = array(tree[1])
            result.frombytes(tree[2])
            return result
        if cls is np.ndarray:
            return np.frombuffer(tree[3], dtype=tree[1]).reshape(tree[2]).copy()
        result = cls.__new__(cls)
        for slot, child in zip(cls.__slots__, tree[1:]):
            object.__setattr__(result, slot, _message(child))
        return result
    return [_message(child) for child in tree]


def _pack(tree):
    return zlib.compress(pickle.dumps(tree, protocol=5), level=1)


def _unpack(image):
    # Only images made by _pack are passed here; external data uses ROS CDR.
    return pickle.loads(zlib.decompress(image))


def freeze(message):
    """Return a private immutable template, retaining exact floating bits."""
    return _pack(_field_tree(message))


def thaw(image):
    """Materialize a fresh message, including independent nested arrays."""
    return _message(_unpack(image))


class FrozenScenes:
    def __init__(self):
        self.entries = TrackedOrderedDict()
        self.semantic_objects = TrackedOrderedDict()
        self.semantic_scenes = TrackedOrderedDict()

    def _tree(self, raw):
        from moveit_msgs.msg import PlanningScene
        from rclpy.serialization import deserialize_message
        raw = bytes(raw)
        image = self.entries.get(raw)
        if image is not None:
            return _unpack(image)
        tree = _field_tree(deserialize_message(raw, PlanningScene))
        # Each unique immutable input is decoded once for this request. The
        # session owns and charges the image; its unchanged cap limits growth.
        self.entries[raw] = _pack(tree)
        return tree

    def decode(self, raw):
        return _message(self._tree(raw))

    def semantic(self, raw):
        raw = bytes(raw)
        result = self.semantic_scenes.get(raw)
        if result is None:
            result = self._digest(self._tree(raw))
            self.semantic_scenes[raw] = result
        return result

    def semantic_message(self, message):
        # Mutable callers must present every actual field on every lookup.
        return self._digest(_field_tree(message))

    def _digest(self, tree):
        return hashlib.sha256(repr(('scene-tree-v1', self._encode(tree))).encode()).hexdigest()

    def _encode(self, tree):
        from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneWorld
        from .search_keys import exact_value, input_key
        if type(tree) is tuple and tree and isinstance(tree[0], type):
            cls = tree[0]
            if cls is CollisionObject:
                # Byte equality includes signed zero, field order and every
                # nested geometry value. No caller hash or object id is trusted.
                raw = pickle.dumps(tree, protocol=5)
                semantic = self.semantic_objects.get(raw)
                if semantic is None:
                    semantic = input_key('collision-object-v1', _message(tree))
                    self.semantic_objects[raw] = semantic
                    while len(self.semantic_objects) > 1024:
                        self.semantic_objects.popitem(last=False)
                return ('collision-object-v1', semantic)
            if cls in (PlanningScene, PlanningSceneWorld):
                return (cls.__module__, cls.__qualname__, tuple(
                    (slot[1:], self._encode(child)) for slot, child in zip(cls.__slots__, tree[1:])))
        if (type(tree) is tuple and tree and type(tree[0]) is tuple
                and tree[0] and tree[0][0] is CollisionObject):
            return tuple(self._encode(child) for child in tree)
        return exact_value(_message(tree))


def decode_scene(raw):
    owner = _CURRENT.get()
    if owner is not None:
        return owner.decode(raw)
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    return deserialize_message(raw, PlanningScene)


def encode_scene(message):
    """Serialize an owned scene and retain its exact image before it changes.

    The serializer binds the cache key to these actual fields. Callers cannot
    provide an unrelated byte key. Retained state contains only compact bytes,
    so later changes to the builder cannot affect any snapshot or reader.
    """
    from rclpy.serialization import serialize_message
    raw = serialize_message(message)
    owner = _CURRENT.get()
    if owner is not None and raw not in owner.entries:
        owner.entries[raw] = freeze(message)
    return raw


def current_entries():
    owner = _CURRENT.get()
    return (owner.entries, owner.semantic_objects, owner.semantic_scenes) if owner is not None else ()


def scene_semantic(raw):
    owner = _CURRENT.get()
    return owner.semantic(raw) if owner is not None else None


def message_semantic(message):
    owner = _CURRENT.get()
    return owner.semantic_message(message) if owner is not None else None


def request_scenes(function):
    @wraps(function)
    def prepare(*args, **kwargs):
        token = _CURRENT.set(FrozenScenes())
        try:
            return function(*args, **kwargs)
        finally:
            _CURRENT.reset(token)
    return prepare
