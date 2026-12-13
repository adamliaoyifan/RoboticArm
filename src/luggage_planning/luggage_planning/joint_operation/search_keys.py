"""Exact checker inputs and separate search-attempt identity.

ROS serialization padding has no semantic value. ROS fields, byte arrays,
ordered joints and complete paths are retained without grid rounding or angle
wrapping. Only Transform quaternion sign is canonicalized.
"""
from .frozen_scene import decode_scene
from .tracked_memory import TrackedDict, TrackedOrderedDict, TrackedDeque

from dataclasses import fields, is_dataclass
from enum import Enum
from collections import OrderedDict
import time
import weakref
from .immutable_joint_path import ImmutableJointPath
import hashlib
import math

from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.joint_operation.search_schedule import pose_key


def scalar_value(value):
    """ROS fixed-size numeric arrays expose NumPy scalars on deserialization."""
    import numpy as np
    if isinstance(value,np.generic):
        converted=value.item()
        if isinstance(converted,np.generic):
            raise ValueError('UNSUPPORTED_ROS_NUMERIC_SCALAR:'+str(value.dtype))
        return converted
    return value


def exact_value(value):
    value=scalar_value(value)
    if isinstance(value, Transform):
        return ('Transform', pose_key(value))
    if isinstance(value, Enum):
        return (type(value).__qualname__, value.value)
    if value is None or isinstance(value, (str, bytes, bool, int)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError('NONFINITE_SEARCH_KEY')
        return value.hex()  # Preserve exact floating inputs, including signed zero.
    if hasattr(value, 'get_fields_and_field_types'):
        return (type(value).__module__, type(value).__qualname__, tuple(
            (name, exact_value(getattr(value, name))) for name in value.get_fields_and_field_types()))
    if is_dataclass(value):
        return (type(value).__module__, type(value).__qualname__, tuple(
            (field.name, exact_value(getattr(value, field.name))) for field in fields(value)))
    if isinstance(value, dict):
        return tuple(sorted((exact_value(key), exact_value(item)) for key, item in value.items()))
    if isinstance(value, (set, frozenset)):
        return tuple(sorted(exact_value(item) for item in value))
    try:
        return tuple(exact_value(item) for item in value)
    except TypeError as error:
        raise ValueError('UNSUPPORTED_SEARCH_KEY_INPUT:'+type(value).__name__) from error


def input_key(kind, *inputs):
    return hashlib.sha256(repr((kind, exact_value(inputs))).encode()).hexdigest()


def attempt_key(witness_key, *, seeds=(), configuration=(), budget_s, allocation=0):
    if not math.isfinite(budget_s) or budget_s <= 0 or type(allocation) is not int or allocation < 0:
        raise ValueError('EXPLICIT_ATTEMPT_BUDGET_ALLOCATION_REQUIRED')
    return input_key('attempt-v1', witness_key, seeds, configuration, float(budget_s), allocation)


def snapshot_fields(snapshot):
    from luggage_planning.joint_operation.connection_guidance import OccupancyGuide
    if type(snapshot) is OccupancyGuide:
        # This is only a proposal scene. Its validity can never match a full
        # snapshot; connection repair still checks the original scene.
        return ('OCCUPANCY_GUIDE_ONLY', snapshot.original_identity,
                snapshot.model_hash, snapshot.omitted_object_ids)
    return (snapshot.scene_revision, snapshot.map_revision, snapshot.geometry_hash,
            snapshot.model_hash, snapshot.world_from_container, snapshot.surface_cdr)


def snapshot_inputs(snapshot):
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message
    return (*snapshot_fields(snapshot), deserialize_message(snapshot.scene_cdr, PlanningScene))


def phase_key(context, query, *, validation=('local-v1', .005, .03, .01, .15)):
    # Context binds tool, hull, current start and observation across every check.
    names = ('model_sha256', 'phase', 'scene', 'box_world', 'box_from_tcp',
             'entry_world', 'exit_world', 'box_wdh', 'pickup_departure')
    return input_key('local-phase-v1', context, tuple((name, getattr(query, name)) for name in names), validation)


def connection_key(context, snapshot, start, goal, *, constraints=None, scene_key=None,
                   validation=('snapshot-joint-path-v2', .01)):
    return input_key('connection-v1', context, snapshot_inputs(snapshot) if scene_key is None else scene_key, tuple(start), tuple(goal),
                     constraints, validation)


class RequestInputKeys:
    """Own immutable snapshots and their semantic digests for one request.

    Identity hits hold the object itself; Python id reuse cannot alias a scene.
    Different CDR padding is normalized once on first sight, preserving the old
    checker-field equality. Supplied content hashes are never trusted alone.
    Exact immutable text/bytes are cached, never a second mutable scene graph.
    """
    def __init__(self, *, content_reuse=False, identity_reuse=False):
        self.content_reuse = content_reuse
        self.identity_reuse = identity_reuse
        from .scene_key_text import SceneKeyText
        from .scene_identity import SceneIdentity
        self.scene_text = SceneIdentity() if identity_reuse else SceneKeyText()
        self.scene_contents = TrackedOrderedDict()
        self.scene_timing = TrackedDict(content_hits=0, decode_s=0., semantic_s=0., hash_s=0.)
        self.snapshots = TrackedDict()
        self.records = TrackedDict()
        self.record_sweep = TrackedDeque()
        self.scene_decodes = 0
        self.scene_hits = 0

    def scene_message(self, message):
        """Digest the actual checker scene, including local payload edits.

        Object subtrees are byte-compared before reuse. Only immutable bytes and semantic identities are
        retained; a mutable ROS message never becomes a memoized identity.
        """
        if self.identity_reuse:
            began = time.monotonic()
            from .frozen_scene import message_semantic
            result = message_semantic(message)
            if result is None:
                result = self.scene_text.digest(message)
            self.scene_timing['semantic_s'] += time.monotonic()-began
            return result
        return hashlib.sha256(self.scene_text.render(message).encode()).hexdigest()

    def prune_dead_records(self, limit=64):
        """Bounded round-robin retirement, without callbacks mutating roots.

        A dead frozen source can no longer be a memo hit. Never remove live
        records or result/attempt witnesses. The queue carries reference identity
        as well as id, so an old entry cannot delete a reused-id replacement.
        """
        for _ in range(min(limit, len(self.record_sweep))):
            key, reference = self.record_sweep.popleft()
            current = self.records.get(key)
            if current is None or current[0] is not reference:
                continue
            if reference() is None:
                del self.records[key]
            else:
                self.record_sweep.append((key, reference))

    def scene(self, snapshot):
        old = self.snapshots.get(id(snapshot))
        if old is not None:
            assert old[0] is snapshot
            self.scene_hits += 1
            return old[1]
        if self.identity_reuse:
            from moveit_msgs.msg import PlanningScene
            from rclpy.serialization import deserialize_message
            began = time.monotonic()
            raw = bytes(snapshot.scene_cdr)
            digest = hashlib.sha256(raw).digest()
            self.scene_timing['hash_s'] += time.monotonic()-began
            cached = self.scene_contents.get(digest)
            if cached is not None and cached[0] == raw:
                semantic = cached[1]
                self.scene_timing['content_hits'] += 1
            else:
                began = time.monotonic()
                from .frozen_scene import scene_semantic
                semantic = scene_semantic(raw)
                if semantic is None:
                    message = decode_scene(raw)
                    self.scene_timing['decode_s'] += time.monotonic()-began
                    semantic = self.scene_message(message)
                else:
                    self.scene_timing['semantic_s'] += time.monotonic()-began
                self.scene_contents[digest] = (raw, semantic)
                self.scene_decodes += 1
                while len(self.scene_contents) > 8:
                    self.scene_contents.popitem(last=False)
            key = input_key('phase-scene-v2', snapshot_fields(snapshot), semantic)
        elif not self.content_reuse:
            key = input_key('phase-scene', snapshot_inputs(snapshot))
            self.scene_decodes += 1
        else:
            from moveit_msgs.msg import PlanningScene
            from rclpy.serialization import deserialize_message
            began = time.monotonic()
            raw = bytes(snapshot.scene_cdr)
            digest = hashlib.sha256(raw).hexdigest()
            self.scene_timing['hash_s'] += time.monotonic()-began
            cached = self.scene_contents.get(digest)
            if cached is not None and cached[0] == raw:
                text = cached[1]
                self.scene_timing['content_hits'] += 1
            else:
                began = time.monotonic()
                decoded = decode_scene(raw)
                self.scene_timing['decode_s'] += time.monotonic()-began
                began = time.monotonic()
                text = self.scene_text.render(decoded)
                self.scene_timing['semantic_s'] += time.monotonic()-began
                self.scene_contents[digest] = (raw, text)
                while len(self.scene_contents)>4:
                    self.scene_contents.popitem(last=False)
                self.scene_decodes += 1
            # Reconstruct the EXACT old input_key preimage. Cache its expensive
            # scene component, not a new digest scheme or a second ROS graph.
            began = time.monotonic()
            fields = repr(exact_value(snapshot_fields(snapshot)))
            preimage = "('phase-scene', (" + fields[:-1] + ', ' + text + '),))'
            key = hashlib.sha256(preimage.encode()).hexdigest()
            self.scene_timing['hash_s'] += time.monotonic()-began
        self.snapshots[id(snapshot)] = (snapshot, key)
        return key

    def compact(self, value):
        from luggage_planning.placement_prior.contracts import Snapshot
        from luggage_planning.joint_operation.connection_guidance import OccupancyGuide
        if isinstance(value, (Snapshot, OccupancyGuide)):
            return ('request-scene-digest-v1', self.scene(value))
        if isinstance(value, Transform):
            return value
        if is_dataclass(value) and not isinstance(value, type):
            # Candidate and plan records may contain snapshots. Hash each
            # immutable record once; mutable records remain fully observable.
            frozen = value.__dataclass_params__.frozen
            old = self.records.get(id(value)) if frozen else None
            if old is not None:
                if old[0]() is value:
                    return old[1]
                # Dead weak memo or reused Python id: recompute the exact key.
                self.records.pop(id(value), None)
            fields_value = tuple((field.name, self.compact(getattr(value, field.name)))
                                 for field in fields(value))
            result = ('request-record-digest-v1', input_key(
                type(value).__module__+'.'+type(value).__qualname__, fields_value))
            # Frozen records containing mutable fields must not be memoized.
            if frozen and self._immutable(value):
                try:
                    reference = weakref.ref(value)
                except TypeError:
                    pass  # Correctness never depends on memoization.
                else:
                    # Retire dead memo entries at an explicit safe boundary.
                    key = id(value)
                    self.records[key] = (reference, result)
                    self.record_sweep.append((key, reference))
            return result
        if isinstance(value, dict):
            return {key: self.compact(item) for key, item in value.items()}
        if isinstance(value, (tuple, list)):
            return tuple(self.compact(item) for item in value)
        return value

    @staticmethod
    def _immutable(value):
        if value is None or isinstance(value, (str, bytes, bool, int, float, Enum, ImmutableJointPath)):
            return True
        if isinstance(value, (tuple, frozenset)):
            return all(RequestInputKeys._immutable(item) for item in value)
        return (is_dataclass(value) and not isinstance(value, type)
                and value.__dataclass_params__.frozen
                and all(RequestInputKeys._immutable(getattr(value, field.name)) for field in fields(value)))
