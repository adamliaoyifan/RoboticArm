"""Keep immutable receive references and pin exact pickup evidence off the ROS path."""
from dataclasses import dataclass, field
import sys
import threading
import time

from luggage_perception.pickup_evidence_store import PickupStore, case_path, lookup, revoke
from luggage_perception.ros_message_adapters import stamp_key_ns


WINDOW_NS = 2_000_000_000
CAMERA_TOPICS = ('rgb', 'depth', 'rgb_info', 'depth_info', 'mask', 'instance_mask', 'cloud', 'detections')
RESULT_TOPICS = ('pick', 'top_domain')


def _size(value):
    """Charge message-owned arrays without copying or iterating the pixels."""
    size = sys.getsizeof(value)
    if isinstance(value, (list, tuple)):
        size += sum(_size(item) for item in value)
    elif hasattr(value, 'get_fields_and_field_types'):
        size += sum(_size(getattr(value, field)) for field in value.get_fields_and_field_types())
    return size


@dataclass(eq=False)
class _Frame:
    topic: str
    message: object
    received_ns: int
    size: int
    stamp_ns: int = None
    frame_id: str = ''
    pins: int = 0


@dataclass
class _Job:
    record: dict
    deadline: int
    suction_capture: object
    frames: list = field(default_factory=list)

    def pin(self, frame):
        frame.pins += 1
        self.frames.append(frame)


class PickupEvidence:
    """One owner per capture root. Callbacks never serialize or wait for disk."""

    def __init__(self, root, *, max_bytes=256 * 1024**2, max_disk_bytes=4 * 1024**3,
                 max_requests=256, clock_ns=time.monotonic_ns, required_topics=CAMERA_TOPICS):
        if any(type(v) is not int or v < 1 for v in (max_bytes, max_disk_bytes, max_requests)):
            raise ValueError('capture limits must be positive integers')
        self._store = PickupStore(root, max_disk_bytes)
        self._seen = {p.name for p in self._store.root.iterdir() if p.is_dir()}
        self._max_bytes = max_bytes
        self._max_requests = max_requests
        self._required = tuple(required_topics)
        self._failure_inputs = ()
        self._clock = clock_ns
        self._coverage_start = clock_ns()
        self._frames = []
        self._active = {}
        self._jobs = []
        self._writing = False
        self._closed = False
        self._cv = threading.Condition()
        self.retained_bytes = self.evictions = self.rejected = 0
        self.errors = {}
        self._thread = threading.Thread(target=self._run, name='pickup-evidence', daemon=True)
        self._thread.start()

    def attach_camera_inputs(self, camera):
        """Attach before spinning. Success records still pin only the consumed pair."""
        self._failure_inputs = ('input_rgb', 'input_depth')
        camera.input_evidence = self.note

    def begin(self, request_id, **metadata):
        key = case_path(self._store.root, request_id).name
        with self._cv:
            if self._closed or not request_id or key in self._seen or len(self._seen) >= self._max_requests:
                self.rejected += 1
                return False
            self._seen.add(key)
            self._active[request_id] = dict(metadata, request_id=request_id, begin_ns=self._clock())
            return True

    def _retain(self, topic, msg, now):
        size = _size(msg)
        while self._frames:
            oldest = next((frame for frame in self._frames if not frame.pins), None)
            if oldest is None:
                break
            # A cold first inference can outlast the two-second failure window.
            needed = oldest.topic in CAMERA_TOPICS and any(
                oldest.received_ns >= record['begin_ns'] for record in self._active.values())
            expired = oldest.received_ns < now - WINDOW_NS and not needed
            if not expired and self.retained_bytes + size <= self._max_bytes:
                break
            if not expired:
                self._coverage_start = max(self._coverage_start, oldest.received_ns + 1)
                self.evictions += 1
            self._frames.remove(oldest)
            self.retained_bytes -= oldest.size
        if self.retained_bytes + size > self._max_bytes:
            self._coverage_start = now + 1
            self.evictions += 1
            return None
        frame = _Frame(topic, msg, now, size)
        header = getattr(msg, 'header', None)
        if header is not None:
            frame.stamp_ns = stamp_key_ns(header.stamp)
            frame.frame_id = header.frame_id
        self._frames.append(frame)
        self.retained_bytes += size
        return frame

    def note(self, topic, msg):
        with self._cv:
            if self._closed:
                return False
            now = self._clock()
            frame = self._retain(topic, msg, now)
            for job in self._jobs:
                if not job.record['success'] and now <= job.deadline:
                    if frame is None:
                        job.record['missing'][topic] = 'ring_limit'
                    else:
                        job.pin(frame)
            return frame is not None

    def _select(self, job, selected, now):
        record = job.record
        for topic in sorted(set(self._required).union(selected)):
            stamp = record['rgb_stamp_ns' if topic in ('rgb', 'rgb_info') else 'depth_stamp_ns']
            if topic in selected:
                msg = selected[topic]
                frame = next((f for f in self._frames if f.topic == topic and f.message is msg), None)
                frame = frame or self._retain(topic, msg, now)
                if frame is None:
                    record['missing'][topic] = 'ring_limit'
                    continue
            else:
                exact = [f for f in self._frames if f.topic == topic and f.stamp_ns == stamp
                         and f.received_ns >= record['begin_ns']]
                if len(exact) != 1:
                    record['missing'][topic] = 'ambiguous' if exact else 'exact_input_missing'
                    continue
                frame = exact[0]
            if topic in CAMERA_TOPICS + RESULT_TOPICS and (
                    not stamp or frame.stamp_ns != stamp):
                record['missing'][topic] = 'stamp_mismatch'
                continue
            if any(name in record and getattr(frame.message, name, record[name]) != record[name]
                   for name in ('instance_id', 'generation')):
                record['missing'][topic] = 'identity_mismatch'
                continue
            if topic == 'pick' and any(
                    candidate.header != frame.message.header
                    or candidate.instance_id != record['instance_id']
                    or candidate.generation != record['generation']
                    for candidate in frame.message.suction_candidates):
                record['missing'][topic] = 'candidate_identity_mismatch'
                continue
            job.pin(frame)

    def end(self, request_id, *, success, reason, observation_id='', rgb_stamp_ns=0,
            depth_stamp_ns=0, selected=None, suction_capture=None, **metadata):
        with self._cv:
            record = self._active.get(request_id)
            if record is None:
                return False
            now = self._clock()
            record.update(metadata)
            record.update(success=success, reason=reason, observation_id=observation_id,
                          rgb_stamp_ns=rgb_stamp_ns, depth_stamp_ns=depth_stamp_ns,
                          end_ns=now, missing={})
            record.update(retained_bytes=self.retained_bytes, evictions=self.evictions)
            job = _Job(record, now if success else now + WINDOW_NS, suction_capture)
            if success:
                self._select(job, selected or {}, now)
            else:
                if self._coverage_start > now - WINDOW_NS:
                    record['missing']['pre_window'] = 'short_history_or_eviction'
                for frame in self._frames:
                    if frame.topic not in RESULT_TOPICS and frame.received_ns >= now - WINDOW_NS:
                        job.pin(frame)
            del self._active[request_id]
            self._jobs.append(job)
            self._cv.notify_all()
            return True

    def _run(self):
        while True:
            with self._cv:
                while not self._jobs and not self._closed:
                    self._cv.wait()
                if not self._jobs:
                    return
                job = min(self._jobs, key=lambda item: item.deadline)
                remaining = job.deadline - self._clock()
                if remaining > 0 and not self._closed:
                    self._cv.wait(remaining / 1e9)
                    continue
                self._jobs.remove(job)
                self._writing = True
                if remaining > 0:
                    job.record['missing']['post_window'] = 'closed_early'
            try:
                if not job.record['success']:
                    # Preserve pre/post context without counting it as an arrival.
                    begin, end = job.record['begin_ns'], job.record['end_ns']
                    lower = job.record.get('source_lower_bound_ns')
                    arrivals = {
                        f.topic for f in job.frames
                        if begin <= f.received_ns <= end and (
                            lower is None or (f.stamp_ns is not None and f.stamp_ns > lower))
                    }
                    seen = {f.topic for f in job.frames}
                    for topic in set(self._required + self._failure_inputs) - arrivals:
                        reason = 'not_received_during_request' if topic in seen else 'not_received'
                        job.record['missing'].setdefault(topic, reason)
                self._store.save(job.record, job.frames, job.suction_capture)
            except Exception as error:
                self.errors[job.record['request_id']] = str(error)
            finally:
                with self._cv:
                    for frame in job.frames:
                        frame.pins -= 1
                    if self._closed and not self._jobs:
                        self._frames.clear()
                        self.retained_bytes = 0
                    job.frames.clear()
                    self._writing = False
                    self._cv.notify_all()

    def flush(self, timeout=5.0):
        with self._cv:
            self._cv.notify_all()
            return self._cv.wait_for(lambda: not self._jobs and not self._writing, timeout)

    def close(self):
        with self._cv:
            for request_id in list(self._active):
                self.end(request_id, success=False, reason='closed')
            self._closed = True
            if not self._jobs and not self._writing:
                self._frames.clear()
                self.retained_bytes = 0
            self._cv.notify_all()
