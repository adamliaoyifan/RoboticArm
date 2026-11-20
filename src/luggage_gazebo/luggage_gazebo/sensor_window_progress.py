"""Bounded simulated-time progress for diagnostic sensor windows.

Arrival stamps use the same simulation clock domain as rosbag --use-sim-time.
This is a wait condition, not proof of recorded bytes: the final bag audit is
still authoritative. Wall time limits waiting even when simulation is paused.
"""
from collections import deque
import threading
import time

FAILURE_SENSOR_TOPICS = ('/camera/color/image_raw', '/camera/depth/image_raw',
                         '/camera/depth/camera_info', '/joint_states', '/tf')
PRE_SECONDS = 10.
POST_SECONDS = 5.
MAX_GAP_SECONDS = 1.


class SensorWindowProgress:
    def __init__(self):
        self.lock = threading.Lock()
        self.stamps = {topic: deque() for topic in FAILURE_SENSOR_TOPICS}
        self.latest_clock_ns = None
        self.clock_reset = False

    def clock(self, stamp_ns):
        with self.lock:
            if self.latest_clock_ns is not None and stamp_ns < self.latest_clock_ns:
                self.clock_reset = True
            self.latest_clock_ns = stamp_ns

    def add(self, topic):
        with self.lock:
            if topic not in self.stamps or self.latest_clock_ns is None:
                return
            rows = self.stamps[topic]
            stamp = self.latest_clock_ns
            if not rows or stamp > rows[-1]:
                rows.append(stamp)
            cutoff = stamp-int((PRE_SECONDS+POST_SECONDS+MAX_GAP_SECONDS)*1e9)
            while len(rows) > 1 and rows[1] < cutoff:
                rows.popleft()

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
                    complete=bool(before and after and gap <= int(MAX_GAP_SECONDS*1e9)))
            return dict(complete=not self.clock_reset and all(row['complete'] for row in details.values()),
                        clock_reset=self.clock_reset, start_ns=start_ns, end_ns=end_ns, topics=details)


def wait_for_window(progress, start_ns, duration_s, wall_budget_s, *,
                    step=time.sleep, clock=time.monotonic):
    started = clock()
    deadline = started+wall_budget_s
    while True:
        result = progress.coverage(start_ns, start_ns+int(duration_s*1e9))
        if result['complete'] or result['clock_reset'] or clock() >= deadline:
            result['elapsed_wall_s'] = clock()-started
            return result
        step(min(.05, max(0., deadline-clock())))
