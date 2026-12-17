"""The study viewer has no planned pose or review-directory fallback."""
import math


class Stream:
    """Validate both clocks and publisher count on receipt and on display."""

    def __init__(self, node, topic, label, seconds):
        self.node, self.topic, self.label = node, topic, label
        self.max_ns = seconds * 1_000_000_000
        self.message = None
        self.stamp = self.arrival = 0
        self.reason = '等待' + label

    def invalidate(self, reason):
        self.message = None
        self.reason = self.label + reason

    def available(self, now, clock):
        if self.node.count_publishers(self.topic) != 1:
            self.invalidate('源缺失或不唯一')
        elif self.message is not None and (
                not -100_000_000 <= now - self.stamp <= self.max_ns
                or not 0 <= clock - self.arrival <= self.max_ns / 1e9):
            self.invalidate('超时或时间异常')
        return self.message is not None

    def receive(self, message, now, clock):
        value = message.header.stamp
        stamp = value.sec * 1_000_000_000 + value.nanosec
        if stamp <= 0 or value.nanosec >= 1_000_000_000 or stamp > now + 100_000_000:
            self.invalidate('时间异常')
        elif stamp <= self.stamp:
            self.invalidate('重复或乱序')
        else:
            self.message, self.stamp, self.arrival = message, stamp, clock
            self.available(now, clock)

    def sample(self, now):
        return dict(stamp=str(self.stamp), ageMs=round((now - self.stamp) / 1e6, 1))


class StudyFeedback:
    def __init__(self, node, topics, model, ordered_angles, live_box):
        self.node, self.model = node, model
        self.ordered_angles, self.live_box = ordered_angles, live_box
        self.sources = dict(joints=Stream(node, topics['joints'][1], '关节', 1),
                            detection=Stream(node, topics['detection'][1], '检测', 2))

    def receive(self, key, message, clock):
        if key in self.sources:
            self.sources[key].receive(message, self.node.get_clock().now().nanoseconds, clock)

    def joints(self, now, clock):
        source = self.sources['joints']
        if not source.available(now, clock):
            return None, source.reason
        try:
            angles = self.ordered_angles(source.message, self.model.names)
        except ValueError as error:
            return None, str(error)
        return dict(self.model.state(angles), **source.sample(now)), '实时'

    def detection(self, now, clock):
        source = self.sources['detection']
        if not source.available(now, clock):
            return dict(reason=source.reason)
        frame = source.message
        box = frame.box
        if frame.header.frame_id != 'world' or frame.header != box.header:
            return dict(reason='检测坐标系或采集时间不匹配')
        if not frame.instance_id.strip() or not frame.pca_valid:
            return dict(reason='等待有效实例和 PCA')
        if not all(math.isfinite(d) and d > 0 for d in (box.width, box.depth)):
            return dict(reason='检测尺寸无效')
        result = dict(source.sample(now), instance=frame.instance_id, generation=frame.generation,
                      measured=[box.width, box.depth, None], reason='仅顶面 · 无实测高度')
        if (frame.geometry_level != frame.GEOMETRY_FULL_3D or not box.height_valid
                or box.height_source != box.HEIGHT_SOURCE_MEASURED_SUPPORT
                or not math.isfinite(box.height) or box.height <= 0):
            return result
        result['measured'][2] = box.height
        geometry = self.live_box(frame, result['measured']) if box.yaw_valid else None
        if not geometry:
            return dict(result, reason='检测姿态无效')
        return dict(result, liveBox=geometry, reason='当前检测')
