"""Bounded diagnostic pre/post window; never supplies planning inputs.

Callbacks only admit immutable CDR bytes. A single owned worker compresses and
writes after trigger; it never holds the admission lock while doing either.
"""
from collections import deque
import gzip
import hashlib
import json
import math
import threading
import time


class ObserverFailureCapture:
    """Keep a rolling pre-window and drain a bounded frozen queue on trigger.

    ``memory_limit`` includes the queued and currently compressed raw record.
    ``record_limit`` bounds Python metadata; disk and index have separate caps.
    Limits refuse new records explicitly rather than blocking ROS callbacks.
    Arrival time is monotonic unless the caller supplies simulation stamps.
    """
    def __init__(self, folder, *, window_s=10., memory_limit=96*1024*1024,
                 disk_limit=256*1024*1024, index_limit=16*1024*1024,
                 record_limit=65536, record_bytes_limit=32*1024*1024, clock=time.monotonic, drain_timeout_s=10.):
        self.folder, self.window_s = folder, window_s
        self.memory_limit, self.disk_limit, self.clock = memory_limit, disk_limit, clock
        self.index_limit, self.record_limit = index_limit, record_limit
        self.record_bytes_limit = record_bytes_limit
        self.drain_timeout_s = drain_timeout_s
        self.rows, self.static = {}, {}
        self.queue = deque()
        self.memory_bytes = self.record_count = 0
        self.peak_memory_bytes = self.peak_record_count = 0
        self.lock = threading.Condition()
        self.stream = self.index = self.worker = None
        self.written = self.index_bytes = self.dropped = 0
        self.memory_evictions = 0
        self.drop_reasons = {}
        self.trigger_time = self.pre_begin = self.pre_end = None
        self.closed = False
        self.writer_error = None
        self.latest_stamp_s = None
        self.post_window_s = self.post_deadline_s = None
        self.post_brackets = set()
        self.outside_post_window = 0

    def _drop(self, reason):
        self.dropped += 1
        self.drop_reasons[reason] = self.drop_reasons.get(reason, 0)+1

    def add(self, topic, ros_type, raw, *, persistent=False, stamp_ns=None):
        now = self.clock()
        stamp_s = now if stamp_ns is None else stamp_ns/1e9
        # serialize_message already returns bytes: bytes(bytes) does not copy.
        row = (now, topic, ros_type, bytes(raw), stamp_s, stamp_ns)
        with self.lock:
            if self.closed:return
            if (self.worker is not None and self.post_window_s is not None
                    and self.post_deadline_s is None and not persistent):
                self.post_deadline_s = stamp_s + self.post_window_s
            if self.post_deadline_s is not None:
                # Preserve each stream's first right-bracketing sample. Later
                # samples are outside this declared window, not lost evidence.
                after = stamp_s > self.post_deadline_s
                if persistent:
                    after = (self.latest_stamp_s or stamp_s) > self.post_deadline_s
                if after:
                    if persistent or topic in self.post_brackets:
                        self.outside_post_window += 1
                        return
                    self.post_brackets.add(topic)
            if self.writer_error:
                self._drop('writer_unavailable')
                return
            if len(raw)>self.record_bytes_limit:
                self._drop('record_bytes_limit')
                return
            if not persistent:self.latest_stamp_s = max(stamp_s, self.latest_stamp_s or stamp_s)
            if self.worker is None:
                if self.latest_stamp_s is not None:self._trim(self.latest_stamp_s-self.window_s)
                if persistent:
                    old = self.static.pop((topic, persistent), None)
                    if old:self._release(old)
                while (self.memory_bytes+len(raw)>self.memory_limit or
                       self.record_count>=self.record_limit):
                    candidates = [(rows[0][0], name) for name,rows in self.rows.items() if rows]
                    if not candidates:
                        self._drop('pre_memory_limit')
                        return
                    _, name = min(candidates)
                    self._release(self.rows[name].popleft())
                    self.memory_evictions += 1
                    self._drop('pre_memory_limit')
                if persistent:self.static[(topic, persistent)] = row
                else:self.rows.setdefault(topic, deque()).append(row)
            else:
                if (self.memory_bytes+len(raw) > self.memory_limit or
                        self.record_count >= self.record_limit):
                    self._drop('writer_queue_limit')
                    return
                self.queue.append(row)
            self.memory_bytes += len(raw)
            self.record_count += 1
            self.peak_memory_bytes = max(self.peak_memory_bytes, self.memory_bytes)
            self.peak_record_count = max(self.peak_record_count, self.record_count)
            self.lock.notify()

    def _release(self, row):
        self.memory_bytes -= len(row[3])
        self.record_count -= 1

    def _trim(self, cutoff):
        # Every topic keeps its own left-bracketing record; a high-rate topic
        # cannot silently erase a slower topic's pre-window boundary.
        for rows in self.rows.values():
            while len(rows)>1 and rows[1][4] < cutoff:
                self._release(rows.popleft())

    def fork_window(self, folder):
        """Reserve a terminal ring before an early operation stream starts.

        Immutable CDR blocks may be shared, but both owners retain and enforce
        their own caps. The caller feeds both captures after this boundary.
        """
        with self.lock:
            if self.worker is not None or self.closed:
                raise RuntimeError('OBSERVER_FORK_REQUIRES_ROLLING_WINDOW')
            other = ObserverFailureCapture(folder, window_s=self.window_s,
                memory_limit=self.memory_limit, disk_limit=256*1024*1024,
                index_limit=self.index_limit, record_limit=self.record_limit,
                record_bytes_limit=self.record_bytes_limit, clock=self.clock,
                drain_timeout_s=self.drain_timeout_s)
            other.rows = {topic:deque(rows) for topic,rows in self.rows.items()}
            other.static = dict(self.static)
            other.memory_bytes = other.peak_memory_bytes = self.memory_bytes
            other.record_count = other.peak_record_count = self.record_count
            other.latest_stamp_s = self.latest_stamp_s
            other.memory_evictions = self.memory_evictions
            other.dropped = self.dropped
            other.drop_reasons = dict(self.drop_reasons)
            return other

    def trigger(self, *, post_window_s=None):
        """Freeze prehistory, optionally bound posthistory in the source clock.

        None retains explicit whole-operation diagnostic streaming. Automatic
        stage captures pass a duration; terminal captures have their own owner
        and remain rolling until the actual terminal boundary.
        """
        with self.lock:
            if self.closed or self.worker is not None:return
            if post_window_s is not None:
                if not math.isfinite(post_window_s) or post_window_s <= 0:
                    raise ValueError('finite positive post window required')
                self.post_window_s = post_window_s
                if self.latest_stamp_s is not None:
                    self.post_deadline_s = self.latest_stamp_s + post_window_s
            self.trigger_time = self.clock()
            retained = sorted((*self.static.values(),
                *(row for rows in self.rows.values() for row in rows)), key=lambda row:row[0])
            if retained:
                dynamic = [row for rows in self.rows.values() for row in rows]
                if dynamic:self.pre_begin,self.pre_end=min(r[0] for r in dynamic),max(r[0] for r in dynamic)
            self.queue.extend(retained)
            self.rows.clear();self.static.clear()
            # Directory/open/compression/flush are all worker-owned.
            self.worker = threading.Thread(target=self._drain, name='observer-cdr-writer', daemon=True)
            self.worker.start()

    def _drain(self):
        try:
            self.folder.mkdir(exist_ok=False)
            with (self.folder/'cdr.gzblocks').open('wb') as self.stream, (self.folder/'index.jsonl').open('w') as self.index:
                while True:
                    with self.lock:
                        while not self.queue and not self.closed:self.lock.wait()
                        if not self.queue:return
                        row = self.queue.popleft()
                    try:self._write(row)
                    finally:
                        with self.lock:self._release(row)
        except Exception as error:
            with self.lock:
                self.writer_error = type(error).__name__+':'+str(error)
                self._drop('writer_io_error')
                while self.queue:self._release(self.queue.popleft())

    def _write(self, row):
        stamp, topic, ros_type, raw, source_s, source_ns = row
        block = gzip.compress(raw, compresslevel=1)
        line = json.dumps(dict(monotonic=stamp, source_stamp_ns=(int(source_s*1e9) if source_ns is None else source_ns),
            topic=topic, ros_type=ros_type, offset=self.written,
            stored_bytes=len(block), raw_bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest()))+'\n'
        if self.written+len(block)>self.disk_limit:
            with self.lock:self._drop('disk_limit')
            return
        if self.index_bytes+len(line.encode())>self.index_limit:
            with self.lock:self._drop('index_limit')
            return
        self.stream.write(block)
        self.index.write(line)
        self.written += len(block);self.index_bytes += len(line.encode())

    def close(self):
        with self.lock:
            self.closed = True
            self.lock.notify_all()
            worker = self.worker
            if worker is None:
                self.rows.clear();self.static.clear()
                self.memory_bytes = self.record_count = 0
                return
        worker.join(self.drain_timeout_s)
        with self.lock:
            if worker.is_alive():self._drop('writer_drain_timeout')
            summary = dict(stored_bytes=self.written, index_bytes=self.index_bytes,
                dropped_records=self.dropped, drop_reasons=dict(self.drop_reasons),
                complete=self.dropped == 0 and not worker.is_alive(),
                writer_active=worker.is_alive(), immutable=not worker.is_alive(), window_s=self.window_s,
                trigger_monotonic_s=self.trigger_time,
                pre_begin_monotonic_s=self.pre_begin,pre_end_monotonic_s=self.pre_end,
                close_monotonic_s=self.clock(),memory_evictions=self.memory_evictions,
                retained_pre_span_s=(None if self.pre_begin is None else self.trigger_time-self.pre_begin),
                memory_limit=self.memory_limit, disk_limit=self.disk_limit,
                index_limit=self.index_limit, record_limit=self.record_limit,
                record_bytes_limit=self.record_bytes_limit,
                peak_memory_bytes=self.peak_memory_bytes, peak_record_count=self.peak_record_count,
                pending_records=self.record_count, writer_error=self.writer_error)
            summary.update(post_window_s=self.post_window_s,
                post_deadline_source_s=self.post_deadline_s,
                post_bracket_topics=sorted(self.post_brackets),
                outside_post_window_records=self.outside_post_window)
        # If opening the destination failed, preserve the error for the driver
        # and let its existing terminal exception handler classify it.
        if not self.folder.exists():raise RuntimeError('OBSERVER_WRITER_FAILED:'+str(self.writer_error))
        (self.folder/'summary.json').write_text(json.dumps(summary)+'\n')
