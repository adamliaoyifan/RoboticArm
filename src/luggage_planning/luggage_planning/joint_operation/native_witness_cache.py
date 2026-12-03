"""Bounded request-local geometric witnesses, never execution authorization.

A witness keeps the original RPC bytes and validation ID. No synthetic response
or new RPC identity is emitted on a hit. Failure/timeout is never negative-cached.
The caller performs current source, attachment and start-state checks on every
use. Exact key bytes confirm a digest hit. One native call runs at a time.
"""
from collections import OrderedDict
from dataclasses import dataclass, field
import hashlib
import threading
import time


@dataclass
class Pending:
    key: bytes
    ready: threading.Event = field(default_factory=threading.Event)
    value: object = None
    error: object = None


class NativeWitnessCache:
    def __init__(self, max_bytes=64*1024*1024):
        self.max_bytes = max_bytes
        self.bytes = 0
        self.entries = OrderedDict()
        self.pending = None
        self.lock = threading.Lock()
        self.hits = self.calls = self.coalesced = 0
        from .scene_key_text import SceneKeyText
        self.scene_text = SceneKeyText(max_bytes=max_bytes//4)

    def run(self, key, calculate, *, deadline, cancelled):
        digest = hashlib.sha256(key).digest()
        with self.lock:
            old = self.entries.get(digest)
            if old is not None and old[0] == key:
                self.entries.move_to_end(digest)
                self.hits += 1
                return old[1], 'hit'
            pending = self.pending
            if pending is not None:
                if pending.key != key:
                    raise RuntimeError('REVALIDATION_BACKEND_BUSY')
                self.coalesced += 1
                owner = False
            else:
                pending = Pending(key)
                self.pending = pending
                self.calls += 1
                owner = True
        if not owner:
            while not pending.ready.is_set():
                if cancelled() or time.monotonic() >= deadline:
                    raise RuntimeError('CANCELLED_OR_DEADLINE')
                pending.ready.wait(min(.01, max(0., deadline-time.monotonic())))
            if pending.error is not None:
                raise RuntimeError(str(pending.error))
            return pending.value, 'coalesced'
        try:
            value = calculate()
            # Value consists only of original validated wire bytes. Accounting
            # charges each payload once; at most one in-flight value is present.
            cost = len(key)+sum(len(part) for part in value)
            with self.lock:
                if not cancelled() and time.monotonic() < deadline and cost <= self.max_bytes-self.scene_text.max_bytes:
                    while self.entries and self.bytes+cost > self.max_bytes-self.scene_text.max_bytes:
                        _, removed = self.entries.popitem(last=False)
                        self.bytes -= removed[2]
                    self.entries[digest] = (key, value, cost)
                    self.bytes += cost
                pending.value = value
            return value, 'call'
        except Exception as error:
            pending.error = error
            raise
        finally:
            with self.lock:
                self.pending = None
                pending.ready.set()


def geometric_request_key(request, model_hash, *, scene_text=None):
    """Keep every collision/curve/constraint input, normalize safe seed states.

    validate_route_node resets each RobotState to defaults then overwrites all
    route joints for every sample. Scene loading can still consume joints for
    objects in moving frames; those seeds remain part of the key. Starting joints are admitted before
    this function and before dispatch. No world, attachment, ACM or robot-model
    data is removed. Scene hashes are rebuilt after normalization.
    """
    import copy
    from .scene_key_text import SceneKeyText, tuple_text
    from .search_keys import exact_value
    renderer = scene_text if scene_text is not None else SceneKeyText()
    value = copy.copy(request)
    value.load_state_scenes = [copy.copy(scene) for scene in request.load_state_scenes]
    value.budget_s = 0.
    for scene in value.load_state_scenes:
        # Loading a world object expressed in a moving link can consume the
        # seed joints before the checker resets its sampled RobotState. Retain
        # the complete seed in that case; only proven world/local frames share.
        independent = (all(obj.header.frame_id == 'world'
                           for obj in scene.world.collision_objects)
            and (not scene.world.octomap.octomap.data
                 or scene.world.octomap.header.frame_id == 'world')
            and all(item.object.header.frame_id == item.link_name
                    for item in scene.robot_state.attached_collision_objects))
        if not independent:
            continue
        scene.robot_state = copy.copy(scene.robot_state)
        scene.robot_state.joint_state = copy.copy(scene.robot_state.joint_state)
        scene.robot_state.joint_state.header = copy.copy(scene.robot_state.joint_state.header)
        scene.robot_state.joint_state.header.stamp = copy.copy(scene.robot_state.joint_state.header.stamp)
        scene.robot_state.joint_state.position = []
        scene.robot_state.joint_state.velocity = []
        scene.robot_state.joint_state.effort = []
        scene.robot_state.joint_state.header.stamp.sec = 0
        scene.robot_state.joint_state.header.stamp.nanosec = 0
    scenes = tuple_text(renderer.render(scene) for scene in value.load_state_scenes)
    value.scene_digest = hashlib.sha256(scenes.encode()).hexdigest()
    value.load_state_scenes = []
    # CDR padding can contain arbitrary bytes. Canonical ROS fields must match
    # even when serializing the same message twice yields different padding.
    return tuple_text((repr(model_hash),repr(exact_value(value)),scenes)).encode()
