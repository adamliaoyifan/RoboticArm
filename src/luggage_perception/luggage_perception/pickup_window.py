"""Single-flight observation requests, keyed by task and camera epochs."""
from collections import OrderedDict
from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class Request:
    request_id: str
    instance_id: str
    generation: int
    after_stamp_ns: int
    timeout_sec: float


@dataclass
class Window:
    request: Request
    identity: tuple
    lower_ns: int
    started_ns: int
    deadline_ns: int
    frames: int = 0
    reason: str = 'DETECT_NO_CLOUD'

    def accepts(self, instance_id, generation, rgb_ns, depth_ns):
        return (self.identity[:2] == (instance_id, generation)
                and min(rgb_ns, depth_ns) > self.lower_ns)


class PickupWindows:
    """Caller serializes transitions. No locks are held while waiting for input."""

    def __init__(self, clock=time.monotonic_ns, retention_sec=30, capacity=128):
        self.clock = clock
        self.retention_ns = int(retention_sec * 1e9)
        self.capacity = capacity
        self.active = None
        self._completed = OrderedDict()

    def begin(self, request, identity, now_ros_ns):
        now = self.clock()
        if (not request.request_id.strip() or not math.isfinite(request.timeout_sec)
                or not 0 < request.timeout_sec <= 120):
            return 'INVALID_REQUEST', None
        previous = self._completed.get(request.request_id)
        if previous is not None:
            window, expires_ns, result = previous
            if request != window.request:
                return 'REQUEST_ID_CONFLICT', None
            if now >= expires_ns or identity != window.identity:
                return 'EXPIRED', None
            return 'COMPLETED', result
        if self.active:
            if request == self.active.request:
                return 'JOIN', self.active
            if request.request_id == self.active.request.request_id:
                return 'REQUEST_ID_CONFLICT', None
            return 'BUSY', None
        if request.instance_id and (request.instance_id, request.generation) != identity[:2]:
            return 'DETECT_STALE_INSTANCE', None
        self.active = Window(request, identity, max(now_ros_ns, request.after_stamp_ns),
                             now, now + int(request.timeout_sec * 1e9))
        return 'START', self.active

    def invalid_reason(self, identity):
        if identity != self.active.identity:
            return 'OBSERVATION_EPOCH_CHANGED'
        if self.clock() >= self.active.deadline_ns:
            return self.active.reason
        return None

    def finish(self, result):
        window = self.active
        self._completed[window.request.request_id] = (
            window, self.clock() + self.retention_ns, result)
        self.active = None
        while len(self._completed) > self.capacity:
            self._completed.popitem(last=False)
