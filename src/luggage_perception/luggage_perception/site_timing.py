"""Bounded receipt-time observations. They cannot prove exposure alignment."""
from collections import deque
from math import ceil


# Nominal Hz, warning age in ms. Cloud stamps are scan starts.
LIMITS = {"joints": (50, 60), "imu": (200, 10), "lidar": (10, 150),
          "color": (15, 200), "depth": (15, 200), "cloud": (15, 250)}


class TimingWindow:
    def __init__(self, stream):
        self.hz, self.limit = LIMITS[stream]
        self.rows = deque(maxlen=self.hz * 4)
        self.previous = None

    def add(self, stamp_ns, receipt_ns, mono):
        gap = None if self.previous is None else (stamp_ns - self.previous) / 1e6
        self.previous = stamp_ns
        self.rows.append((mono, stamp_ns, (receipt_ns - stamp_ns) / 1e6, gap))

    def summary(self, now):
        while self.rows and now - self.rows[0][0] > 3:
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
        if gaps and max(gaps) > 3_000 / self.hz:
            issues.append("gap")
        return dict(n=len(ages), age_p50_ms=round(ages[len(ages)//2], 3),
                    age_p95_ms=round(p95, 3), silence_ms=round(silence*1000, 1),
                    max_gap_ms=round(max(gaps, default=0), 3), issues=issues)


def pair_counts(color, depth, now):
    # Ignore both edges of the receipt window so in-flight pairs can complete.
    def stamps(window, margin):
        return {s for t, s, _, _ in window.rows if margin <= now-t <= 3-margin}
    left, right = stamps(color, .25), stamps(depth, .25)
    return {"matched": len(left & right),
            "unmatched": len(left - stamps(depth, 0)) + len(right - stamps(color, 0))}
