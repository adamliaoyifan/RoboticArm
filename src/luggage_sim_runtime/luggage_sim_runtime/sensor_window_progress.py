"""Bounded simulated-time progress for diagnostic sensor windows.

Source stamps use the same simulation clock domain as rosbag --use-sim-time.
Clock callbacks are independent of sensor callbacks; source-stamped messages do
not inherit a stale clock sample when the executor is busy.
This is a wait condition, not proof of recorded bytes: the final bag audit is
still authoritative. Wall time limits waiting even when simulation is paused.
"""
from collections import deque
import math
import threading
import time

RELEASED_STAGE = 'apply_release_and_validate_retreat'
FAILURE_SENSOR_TOPICS = ('/camera/color/image_raw', '/camera/depth/image_raw',
                         '/camera/depth/camera_info', '/joint_states', '/tf')
PRE_SECONDS = 10.
POST_SECONDS = 5.
FAILURE_HOLD_SECONDS = 25.
MAX_GAP_SECONDS = 1.
MAX_STAMPS_PER_TOPIC = 65536


class SensorWindowProgress:
    def __init__(self, *, retention_s=PRE_SECONDS+POST_SECONDS+MAX_GAP_SECONDS):
        self.retention_ns = int(retention_s*1e9)
        self.lock = threading.Lock()
        self.stamps = {topic: deque() for topic in FAILURE_SENSOR_TOPICS}
        self.latest_clock_ns = None
        self.clock_reset = False
        self.history_overflow = False

    def clock(self, stamp_ns):
        with self.lock:
            if self.latest_clock_ns is not None and stamp_ns < self.latest_clock_ns:
                self.clock_reset = True
            self.latest_clock_ns = stamp_ns

    def boundary_ns(self):
        """Conservative boundary: never start behind an already seen sensor."""
        with self.lock:
            stamps = [rows[-1] for rows in self.stamps.values() if rows]
            if self.latest_clock_ns is not None:stamps.append(self.latest_clock_ns)
            return max(stamps) if stamps else None

    def add(self, topic, stamp_ns=None):
        with self.lock:
            if topic not in self.stamps:return
            stamp = self.latest_clock_ns if stamp_ns is None else stamp_ns
            if stamp is None:return
            rows = self.stamps[topic]
            if not rows or stamp > rows[-1]:
                rows.append(stamp)
            cutoff = stamp-self.retention_ns
            while len(rows) > 1 and rows[1] < cutoff:
                rows.popleft()
            while len(rows)>MAX_STAMPS_PER_TOPIC:
                rows.popleft()
                self.history_overflow = True

    def coverage(self, start_ns, end_ns):
        with self.lock:
            details = {}
            for topic, rows in self.stamps.items():
                before = [stamp for stamp in rows if stamp <= start_ns]
                after = [stamp for stamp in rows if stamp >= end_ns]
                window = [stamp for stamp in rows if
                          (before[-1] if before else start_ns) <= stamp <=
                          (after[0] if after else end_ns)]
                gap = max((b-a for a, b in zip(window, window[1:])), default=0)
                details[topic] = dict(samples=len(window), maximum_gap_ns=gap,
                    first_ns=rows[0] if rows else None, last_ns=rows[-1] if rows else None,
                    complete=bool(before and after and gap <= int(MAX_GAP_SECONDS*1e9)))
            return dict(complete=(self.latest_clock_ns is not None and not self.clock_reset
                                 and not self.history_overflow and all(row['complete'] for row in details.values())),
                        clock_reset=self.clock_reset, clock_missing=self.latest_clock_ns is None,
                        history_overflow=self.history_overflow, latest_clock_ns=self.latest_clock_ns,
                        start_ns=start_ns, end_ns=end_ns, topics=details)


def wait_for_window(progress, start_ns, duration_s, wall_budget_s, *,
                    step=time.sleep, clock=time.monotonic):
    if type(wall_budget_s) not in (int, float) or not 0 <= wall_budget_s < math.inf:
        raise ValueError('INVALID_FAILURE_HOLD')
    end_ns = start_ns + int(duration_s * 1e9)
    started = previous = clock()
    while True:
        result = progress.coverage(start_ns, end_ns)
        # Coverage can become complete during a scheduler stall or a lock wait.
        # Sample once after the snapshot for both the verdict and the receipt.
        observed = clock()
        if (type(previous) not in (int, float) or type(observed) not in (int, float)
                or not 0 <= previous <= observed < math.inf):
            raise ValueError('INVALID_FAILURE_WAIT_CLOCK')
        elapsed = observed - started
        if result['complete'] or result['clock_reset'] or elapsed >= wall_budget_s:
            result.update(complete=result['complete'] and elapsed <= wall_budget_s,
                          started_monotonic_s=started, finished_monotonic_s=observed,
                          elapsed_wall_s=elapsed, wall_budget_s=wall_budget_s)
            return result
        previous = observed
        step(min(.05, wall_budget_s - elapsed))
