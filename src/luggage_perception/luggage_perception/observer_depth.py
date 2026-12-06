"""Bounded acquisition-paired depth conversion and separate stationary admission.

No geometry inference, scene lookup or semantic selection occurs here. Conversion
keeps measured rays even during motion; only admitted stationary rays reach OCC.
TF at the acquisition stamp belongs to the downstream acquisition-time filter.
"""
from collections import OrderedDict

from luggage_perception.container_depth_observer import depth_cloud, stamp_ns
from luggage_perception.motion_stability_filter import MotionStabilityGate


class SettledDepthRays:
    def __init__(self, *, stride=4, max_age_s=1.0, max_rate_hz=0.0):
        if type(stride) is not int or stride < 1 or max_age_s <= 0:
            raise ValueError('positive depth stride and age required')
        if not 0 <= max_rate_hz < float('inf'):
            raise ValueError('finite non-negative depth rate required')
        self.stride, self.max_age_s, self.max_rate_hz = stride, max_age_s, max_rate_hz
        self.images, self.infos = OrderedDict(), OrderedDict()
        self.gate = MotionStabilityGate(joint_names=['elfin_joint%d'%i for i in range(1,7)])
        self.last_stamp = 0
        self.last_rate_window = -1
        self.counters = dict(converted=0, overflow=0,
                             stale=0, motion_refused=0, paced_out=0)

    def store(self, kind, message):
        if kind not in ('image', 'info'):
            raise ValueError('INVALID_DEPTH_INPUT_KIND')
        buffer = self.images if kind == 'image' else self.infos
        buffer[stamp_ns(message)] = message
        while len(buffer) > 8:
            discarded, _ = buffer.popitem(last=False)
            if discarded > self.last_stamp:
                self.counters['overflow'] += 1

    def joints(self, message):
        stamp = stamp_ns(message)/1e9
        self.gate.update(message.name, message.position, message.velocity, stamp=stamp, now=stamp)

    def convert_next(self, now_s):
        """Convert newest complete pair once; work/storage stay bounded at 8 pairs.

        This method does not authorize occupancy integration. The node invokes
        it on both input callbacks, so either arrival order completes a pair.
        """
        for stamp in sorted(self.images.keys() & self.infos.keys(), reverse=True):
            if stamp <= self.last_stamp:
                continue
            age = now_s-stamp/1e9
            if age < 0:
                continue
            if age > self.max_age_s:
                self.images.pop(stamp)
                self.infos.pop(stamp)
                self.counters['stale'] += 1
                continue
            image, info = self.images[stamp], self.infos[stamp]
            # Fail closed before advancing the consumed stamp on malformed input.
            cloud = depth_cloud(image, info, stride=self.stride)
            self.last_stamp = stamp
            self.counters['converted'] += 1
            return cloud, 'OBSERVED_OPTICAL_RAYS'
        return None, 'NO_FRESH_PAIRED_DEPTH'

    def admit(self, cloud, now_s):
        if not self.gate.accepts_cloud(stamp_ns(cloud)/1e9, now_s):
            self.counters['motion_refused'] += 1
            return None, 'ROBOT_NOT_SETTLED'
        if self.max_rate_hz > 0:
            # One admitted frame per rate window on the acquisition clock, so a faster
            # source averages the configured rate instead of locking to its beat.
            window = stamp_ns(cloud)//round(10**9/self.max_rate_hz)
            if window == self.last_rate_window:
                self.counters['paced_out'] += 1
                return None, 'DEPTH_PACED_OUT'
            self.last_rate_window = window
        return cloud, 'OBSERVED_OPTICAL_RAYS'

    def next_cloud(self, now_s):
        """Compatibility interface for consumers requiring stationary rays."""
        cloud, reason = self.convert_next(now_s)
        return self.admit(cloud, now_s) if cloud is not None else (None, reason)
