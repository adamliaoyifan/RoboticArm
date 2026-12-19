"""Bounded detector work. Clearing a session never closes its consumers."""

from collections import deque
import threading
import time
from types import MappingProxyType

from . import ros_message_adapters as adapters
from .suction_work_queue import PreparedFrame, SuctionWorker


class LatestEstimateQueue(object):
    """One in-flight estimate, and at most one newer pair waiting.

    Callbacks only submit. A later pair normally replaces the one waiting.
    An optional policy retains fresh measured work across held-only updates, and
    an older stamp cannot overwrite a newer one. ``take`` blocks until a
    pair is waiting or ``close`` is called.
    """

    def __init__(self, trace_enabled=False, retain_pending=None, report=None):
        self._report = report
        self._retain_pending = retain_pending
        self._cond = threading.Condition()
        self._pending = None
        self._stop = False
        self._coalesced = 0
        self._trace = deque(maxlen=256) if trace_enabled else None

    def _record(self, event, key, cloud_msg, replaced=None):
        # Called under the queue lock; retain metadata only, never cloud bytes.
        if self._trace is None:
            return
        try:
            source = adapters.source_from_cloud_msg(cloud_msg)
        except (AttributeError, TypeError, ValueError):
            source = None
        self._trace.append(dict(event=event, stamp_key=key, source=source,
                                replaced_stamp_key=replaced,
                                monotonic_sec=time.monotonic()))

    def trace_snapshot(self):
        with self._cond:
            return [dict(row) for row in (self._trace or ())]

    @property
    def coalesced(self):
        with self._cond:
            return self._coalesced

    def submit(self, inputs):
        if self._report:
            self._report("joined", inputs.yolo, inputs=inputs)
        with self._cond:
            if self._stop:
                return
            pending = self._pending
            if pending is not None:
                self._coalesced += 1
                if inputs.key < pending.key:
                    self._record('discard_older', inputs.key, inputs.cloud)
                    if self._report:
                        self._report("replaced", inputs.yolo)
                    return
                if self._retain_pending and self._retain_pending(pending, inputs):
                    self._record('retain_measure', inputs.key, inputs.cloud, pending.key)
                    if self._report:
                        self._report("replaced", inputs.yolo)
                    return
                if self._report:
                    self._report('replaced', pending.yolo)
            self._record('submit', inputs.key, inputs.cloud, pending.key if pending else None)
            self._pending = inputs
            self._cond.notify()

    def take(self):
        with self._cond:
            self._cond.wait_for(lambda: self._stop or self._pending is not None)
            if self._stop:
                return None
            inputs, self._pending = self._pending, None
            self._record('take', inputs.key, inputs.cloud)
            return inputs

    def clear(self):
        with self._cond:
            self._pending = None

    def close(self):
        with self._cond:
            self._pending = None
            self._stop = True
            self._cond.notify_all()


class DetectorWorkers:
    """One geometry worker. Only the final consumer may touch evaluator state."""

    def __init__(self, *, prepare, finish, error, retain, trace, debug, async_suction):
        self._prepare = prepare
        self._finish = finish
        self._error = error
        self._trace = trace
        self.drops = 0
        self.queue = LatestEstimateQueue(debug, retain, trace)
        self.suction = (SuctionWorker(self._consume, error, self._drop, retain)
                        if async_suction else None)
        self.thread = threading.Thread(target=self._run, name="luggage_detector_estimate",
                                       daemon=True)
        self.thread.start()

    def submit(self, inputs):
        self.queue.submit(inputs)

    def _run(self):
        while True:
            inputs = self.queue.take()
            if inputs is None:
                return
            try:
                if self._trace:
                    self._trace("started", inputs.yolo)
                if self.suction is None:
                    self._finish(inputs, None)
                    continue
                timing = {}
                start = time.monotonic()
                top = self._prepare(inputs, timing)
                if top is None:
                    continue
                timing["top_prepare_ms"] = (time.monotonic() - start) * 1000
                self.suction.submit(PreparedFrame(inputs, top, MappingProxyType(timing)))
            except Exception as exc:
                self._error(exc)

    def _consume(self, prepared):
        self._finish(prepared.inputs, prepared)

    def _drop(self, prepared):
        self.drops += 1
        if self._trace:
            self._trace("replaced", prepared.inputs.yolo, "suction_pending")

    def clear(self):
        self.queue.clear()
        if self.suction:
            self.suction.clear()

    def close(self):
        deadline = time.monotonic() + 2.
        self.queue.close()
        stopped = self.suction is None or self.suction.close()
        self.thread.join(max(0., deadline - time.monotonic()))
        if self.thread.is_alive() or not stopped:
            raise RuntimeError("detector workers did not stop within two seconds")


def retain_measured_estimate(pending, incoming, *, identity, now_ns, max_age):
    from luggage_perception.estimate_queue_policy import (
        EstimateEvidence, retain_measured_pending)
    from luggage_perception.semantic_segmenter import observation_source_for_detections

    def evidence(pair):
        yolo, cloud = pair.yolo, pair.cloud
        key = pair.key
        source = observation_source_for_detections(
            yolo.detections, adapters.source_from_cloud_msg(cloud))
        return EstimateEvidence(
            key[0]*1_000_000_000+key[1], int(yolo.generation),
            str(yolo.instance_id), source,
            sum(int(det.label) == 2 for det in yolo.detections))

    old = evidence(pending)
    if (old.generation, old.instance_id) != identity:
        return False
    return retain_measured_pending(
        old, evidence(incoming),
        now_ns=now_ns,
        max_age_ns=int(max_age*1_000_000_000))
