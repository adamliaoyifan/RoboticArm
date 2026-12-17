"""A single consumer owns the evaluator and all completed-frame state."""

from dataclasses import dataclass
from threading import Condition, Thread
from typing import Mapping

from .detector_acquisition import Acquisition


@dataclass(frozen=True)
class PreparedFrame:
    inputs: Acquisition
    acquisition: object
    timing: Mapping

    @property
    def stamp_ns(self):
        return self.inputs.stamp_ns


class SuctionWorker:
    """One running frame and one pending frame. Never parallelize the evaluator."""

    def __init__(self, consume, on_error, on_drop, retain):
        self._consume = consume
        self._on_error = on_error
        self._on_drop = on_drop
        self._retain = retain
        self._condition = Condition()
        self._pending = None
        self._closed = False
        self._thread = Thread(target=self._run, name="suction_evaluation", daemon=True)
        self._thread.start()

    def submit(self, frame):
        with self._condition:
            old = self._pending
            if self._closed:
                dropped = frame
            elif old and self._retain(old.inputs, frame.inputs):
                dropped = frame
            else:
                self._pending = frame
                dropped = old
                self._condition.notify()
        if dropped is not None:
            self._on_drop(dropped)

    def clear(self):
        with self._condition:
            dropped, self._pending = self._pending, None
        if dropped is not None:
            self._on_drop(dropped)

    def close(self, timeout=2.0):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self.clear()
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._pending is not None)
                if self._closed:
                    return
                frame, self._pending = self._pending, None
            try:
                self._consume(frame)
            except Exception as exc:
                self._on_error(exc)
