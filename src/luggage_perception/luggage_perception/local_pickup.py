"""Explicit in-process pickup links. Published ROS objects are read-only.

Each consumer drains its bounded mailbox on its own executor callback group.
No GPU or geometry work runs on the camera publisher's thread.
"""
from collections import deque
from functools import partial
from threading import Lock


class _Mailbox:
    def __init__(self, node, group):
        self._lock = Lock()
        self._pending = deque()
        self._guard = node.create_guard_condition(self._drain, callback_group=group)

    def send(self, callback, depth, message):
        with self._lock:
            # KEEP_LAST applies per input, even if another input is idle.
            if sum(cb is callback for cb, _ in self._pending) >= depth:
                for i, (cb, _) in enumerate(self._pending):
                    if cb is callback:
                        del self._pending[i]
                        break
            self._pending.append((callback, message))
        self._guard.trigger()

    def _drain(self):
        with self._lock:
            batch, self._pending = self._pending, deque()
        for callback, message in batch:
            callback(message)


class _Output:
    def __init__(self, mirror):
        self.mirror = mirror
        self.listeners = []
        self._record = None

    def record_to(self, evidence, channel):
        self._record = partial(evidence.note, channel)

    def get_subscription_count(self):
        return len(self.listeners) + (self.mirror.get_subscription_count() if self.mirror else 0)

    def publish(self, message):
        if self._record is not None:
            self._record(message)
        for send in self.listeners:
            send(message)
        if self.mirror is not None:
            self.mirror.publish(message)


class LocalPickup:
    """Build producers before readers and reject a disconnected profile at startup."""

    def __init__(self, compatibility_outputs=False):
        self.compatibility_outputs = compatibility_outputs
        self._writers = {}
        self._mailboxes = {}

    def output(self, node, kind, topic, qos):
        key = node.resolve_topic_name(topic), kind
        if key in self._writers:
            raise ValueError(f"duplicate pickup output {key}")
        mirror = node.create_publisher(kind, topic, qos) if self.compatibility_outputs else None
        self._writers[key] = _Output(mirror)
        return self._writers[key]

    def connect(self, node, kind, topic, callback, qos, *, callback_group=None):
        key = node.resolve_topic_name(topic), kind
        if key not in self._writers:
            raise ValueError(f"unconnected pickup input {key} on {node.get_name()}")
        group = callback_group or node.default_callback_group
        if group not in self._mailboxes:
            self._mailboxes[group] = _Mailbox(node, group)
        send = partial(self._mailboxes[group].send, callback, qos.depth)
        self._writers[key].listeners.append(send)


def pickup_outputs(node, local):
    return node.create_publisher if local is None else partial(local.output, node)


def pickup_inputs(node, local):
    return node.create_subscription if local is None else partial(local.connect, node)
