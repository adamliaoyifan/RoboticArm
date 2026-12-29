"""Receipt-time diagnostics. A short delay does not establish clock lock."""

from collections import Counter, deque
from math import ceil


STREAM_HZ = {"imu": 200, "lidar": 10, "color": 15, "depth": 15, "cloud": 15}
AGE_WARNING_MS = {"joints": 60, "imu": 10, "lidar": 150, "color": 200,
                  "depth": 200, "cloud": 250}
WINDOW_S = 3
GAP_PERIODS = 3
PAIR_MARGIN_S = .25


class TimingWindow:
    def __init__(self, stream, *, joint_hz=None, epoch=0):
        if stream == "joints" and joint_hz not in (50, 100):
            raise ValueError("choose the active joint publisher rate (50 or 100 Hz)")
        self.hz = joint_hz if stream == "joints" else STREAM_HZ[stream]
        self.limit = AGE_WARNING_MS[stream]
        self.epoch = epoch
        self.rows = deque(maxlen=self.hz * (WINDOW_S + 1))
        self.previous = None
        self.latched = set()

    def add(self, stamp_ns, receipt_ns, mono):
        gap = None if self.previous is None else (stamp_ns - self.previous) / 1e6
        self.previous = stamp_ns
        if gap is not None:
            if gap <= 0:
                self.latched.add("non_increasing")
            if gap > 1000 * GAP_PERIODS / self.hz:
                self.latched.add("gap")
        if len(self.rows) == self.rows.maxlen and mono - self.rows[0][0] <= WINDOW_S:
            self.latched.add("overflow")
        self.rows.append((mono, stamp_ns, (receipt_ns - stamp_ns) / 1e6, gap))

    def summary(self, now):
        while self.rows and now - self.rows[0][0] > WINDOW_S:
            self.rows.popleft()
        if not self.rows:
            return {"issues": ["missing"], "n": 0}
        ages = sorted(row[2] for row in self.rows)
        gaps = [row[3] for row in self.rows if row[3] is not None]
        p95 = ages[ceil(.95 * len(ages)) - 1]
        silence = now - self.rows[-1][0]
        issues = []
        if silence > .5:
            issues.append("stale")
        if len(ages) < 3:
            issues.append("warming")
        if min(ages) < -10:
            issues.append("future")
        if p95 > self.limit:
            issues.append("late")
        if gaps and min(gaps) <= 0:
            issues.append("non_increasing")
        if gaps and max(gaps) > 1000 * GAP_PERIODS / self.hz:
            issues.append("gap")
        self.latched.update(set(issues) - {"warming"})
        return dict(n=len(ages), age_p50_ms=round(ages[len(ages)//2], 3),
                    age_p95_ms=round(p95, 3), silence_ms=round(silence*1000, 1),
                    max_gap_ms=round(max(gaps, default=0), 3), issues=issues)


def pair_counts(color, depth, now):
    def stamps(window, margin):
        return Counter(s for t, s, _, _ in window.rows
                       if margin <= now-t <= WINDOW_S-margin)

    left, right = stamps(color, PAIR_MARGIN_S), stamps(depth, PAIR_MARGIN_S)
    if color.epoch != depth.epoch:
        return {"matched": 0, "unmatched": sum(left.values()) + sum(right.values())}
    return {"matched": sum((left & right).values()),
            "unmatched": sum((left - stamps(depth, 0)).values())
                       + sum((right - stamps(color, 0)).values())}
