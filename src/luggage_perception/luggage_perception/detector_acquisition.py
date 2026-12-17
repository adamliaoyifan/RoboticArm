"""Exact-stamp input history for one detector. The session lock orders all calls."""

from collections import Counter, OrderedDict, deque
from dataclasses import dataclass
import time

from .detection_frame_join import ExactStampJoin
from .platform_free_pipeline import GeometryStatusGate


@dataclass(frozen=True)
class Acquisition:
    """Published payloads are borrowed read-only, including on LocalPickup links."""

    epoch: int
    session: int
    generation: int
    instance_id: str
    stamp_ns: int
    config_digest: str
    yolo: object
    cloud: object
    depth: object
    mask: object
    labels: object
    rgb: object
    intrinsics: object
    geometry: tuple

    @property
    def key(self):
        return divmod(self.stamp_ns, 10**9)


class AcquisitionBuffer:
    """Hold 15 primary-clock samples over one second, and eight RGB views."""

    capacity = 15

    def __init__(self, join_size, status_size, wait_sec, *, need_mask=False, need_labels=False):
        self.join = ExactStampJoin(join_size)
        self.geometry = GeometryStatusGate(status_size)
        self.wait_sec = wait_sec
        self.need_mask = need_mask
        self.need_labels = need_labels
        self.counts = Counter()
        self.intrinsics = None
        self._depth = OrderedDict()
        self._instances = OrderedDict()
        self._labels = {}
        self._rgb = {}
        self._waiting = OrderedDict()
        self._ready = deque()

    def clear(self):
        self.join.clear()
        self.geometry = GeometryStatusGate(self.geometry.maxlen)
        self._depth.clear()
        self._instances.clear()
        self._labels.clear()
        self._rgb.clear()
        self._waiting.clear()
        self._ready.clear()

    def add_image(self, key, message, *, instance=False):
        buf = self._instances if instance else self._depth
        prefix = "instance_mask" if instance else "raw"
        self.counts[prefix + "_received"] += 1
        buf[key] = message
        while len(buf) > self.capacity:
            buf.popitem(last=False)
            self.counts[prefix + "_evicted"] += 1
        sec, ns = max(buf)
        for old in list(buf):
            if old < (sec - 1, ns):
                del buf[old]
                self.counts[prefix + "_horizon_evicted"] += 1
        self._drain()

    def add_labels(self, key, labels):
        self._labels[key] = labels
        while len(self._labels) > self.capacity:
            del self._labels[min(self._labels)]
        self._drain()

    def add_rgb(self, key, view):
        if view is None:
            self._rgb.pop(key, None)
            return
        self._rgb[key] = view
        while len(self._rgb) > 8:
            del self._rgb[min(self._rgb)]

    def _complete(self, key):
        return (key in self._depth and (not self.need_mask or key in self._instances)
                and (not self.need_labels or key in self._labels))

    def park(self, key, pair):
        """Return immediate work. Revisit late or missing rasters on the timer."""
        if self._complete(key):
            return pair
        self._waiting[key] = pair, time.monotonic()
        self.counts["support_wait_parked"] += 1
        if len(self._waiting) > 8:
            self.counts["support_wait_expired"] += 1
            return self._waiting.popitem(last=False)[1][0]

    def _drain(self):
        now = time.monotonic()
        for key, (pair, started) in list(self._waiting.items()):
            complete = self._complete(key)
            if not complete and now - started <= self.wait_sec:
                continue
            del self._waiting[key]
            outcome = "completed" if complete else "expired"
            self.counts["support_wait_" + outcome] += 1
            self._ready.append((key, pair))
            if len(self._ready) > 4:
                self._ready.popleft()
                self.counts["support_ready_dropped"] += 1

    def ready(self):
        self._drain()
        if self._ready:
            self.counts["support_ready_dropped"] += len(self._ready) - 1
            pair = max(self._ready, key=lambda item: item[0])[1]
            self._ready.clear()
            return pair

    def snapshot(self, key, yolo, cloud, epoch, session, config_digest):
        """Freeze availability too. Later callbacks cannot fill a missing input."""
        sec, ns = key
        return Acquisition(
            epoch, session, int(yolo.generation), str(yolo.instance_id),
            sec * 10**9 + ns, config_digest, yolo, cloud, self._depth.get(key),
            self._instances.get(key), self._labels.get(key), self._rgb.get(key),
            self.intrinsics, self.geometry.evaluate(sec, cloud_stamp_nanosec=ns))

    def __len__(self):
        return len(self._depth)
