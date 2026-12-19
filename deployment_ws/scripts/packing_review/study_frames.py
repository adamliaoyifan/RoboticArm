"""Read-only joins for one box, keyed by the original sensor stamp."""
from collections import deque
from dataclasses import dataclass
from time import monotonic

import numpy as np
from luggage_msgs.msg import DirectedSuctionQueryV2, YoloDetections
from luggage_msgs.srv import EvaluateFrozenSuctionV2, RetainSuctionObservationV2
from luggage_perception.frozen_suction_service import binding_from_message
from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image

from arrival import stamp_ns, valid_digest

RGB = '/camera/d555/color/image_raw'
DEPTH = '/camera/d555/aligned_depth_to_color/image_raw'
YOLO = '/luggage/semantic/yolo_detections'


def iou(a, b):
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    area = sum((x1-x0)*(y1-y0) for x0, y0, x1, y1 in (a, b))
    return intersection / (area - intersection)


class Continuity:
    """One irreversible loss per arrival. A matching ID alone cannot restore a track."""

    def __init__(self, instance_id, generation, roi_xyxy, optical_frame_id):
        self.identity = (instance_id, generation)
        self.roi, self.frame_id = tuple(roi_xyxy), optical_frame_id
        self.last_stamp_ns = 0
        self.first = self.previous = self.sequence = None
        self.failure = ''

    def require_recent(self, now_ns):
        # A silent camera cannot report the next inter-frame gap.
        if self.first and now_ns-self.last_stamp_ns > 10**9:
            self.failure = self.failure or 'CONTINUITY_GAP'
        if self.failure:
            raise ValueError(self.failure)

    def observe(self, msg):
        if self.failure:
            raise ValueError(self.failure)
        stamp = stamp_ns(msg)
        gap = stamp - self.last_stamp_ns if self.first else 0
        try:
            if ((msg.instance_id, msg.generation) != self.identity
                    or msg.header.frame_id != self.frame_id):
                raise ValueError('TRACK_RESET')
            if stamp <= self.last_stamp_ns:
                raise ValueError('NONINCREASING_STAMP')
            if gap > 10**9 or (self.first and msg.frame_seq != self.sequence + 1):
                raise ValueError('CONTINUITY_GAP')
            if len(msg.detections) != 1 or msg.detections[0].held:
                raise ValueError('TARGET_LOST_OR_AMBIGUOUS')
            box = tuple(map(int, msg.detections[0].bbox))
            x0, y0, x1, y1 = box
            left, top, right, bottom = self.roi
            if not (0 <= left <= x0 < x1 <= right <= msg.image_width
                    and 0 <= top <= y0 < y1 <= bottom <= msg.image_height):
                raise ValueError('OUTSIDE_PICKUP_REGION')
            initial, adjacent = iou(self.first or box, box), iou(self.previous or box, box)
            if min(initial, adjacent) < .5:
                raise ValueError('TARGET_CHANGED')
        except ValueError as error:
            self.failure = str(error)
            raise
        self.first = self.first or box
        self.previous, self.last_stamp_ns, self.sequence = box, stamp, msg.frame_seq
        return dict(stamp_ns=stamp, sequence=msg.frame_seq, bbox=box, gap_ns=gap,
                    initial_iou=initial, adjacent_iou=adjacent)


@dataclass(frozen=True)
class Frame:
    rgb: Image
    depth: Image
    yolo: YoloDetections
    roi: tuple
    bbox: tuple
    valid_depth_fraction: float
    box: object
    domain: object
    suction: object


def join_frame(rgb, depth, yolo, region, frame_id, box, domain, suction):
    if (not rgb or not depth or not yolo or rgb.header != depth.header or yolo.header != rgb.header
            or rgb.header.frame_id != frame_id or rgb.header.stamp != box.header.stamp
            or domain.header != box.header or suction.header != box.header
            or (yolo.instance_id, yolo.generation) != (domain.instance_id, domain.generation)):
        raise ValueError('SAME_FRAME_EVIDENCE_REQUIRED')
    width, height = region.image_size
    if ((rgb.width, rgb.height) != region.image_size or (depth.width, depth.height) != region.image_size
            or (yolo.image_width, yolo.image_height) != region.image_size
            or rgb.encoding not in ('rgb8', 'bgr8') or depth.encoding != '16UC1'
            or rgb.step < width*3 or depth.step < width*2
            or len(rgb.data) != height*rgb.step or len(depth.data) != height*depth.step):
        raise ValueError('INVALID_RGBD')
    Continuity(domain.instance_id, domain.generation, region.bbox, frame_id).observe(yolo)
    bbox = tuple(map(int, yolo.detections[0].bbox))
    left, top, right, bottom = bbox
    values = np.ndarray((height, width), '>u2' if depth.is_bigendian else '<u2', depth.data,
                        strides=(depth.step, 2))[top:bottom, left:right]
    valid = np.count_nonzero(values) / values.size
    if not valid:
        raise ValueError('NO_MEASURED_DEPTH')
    return Frame(rgb, depth, yolo, region.bbox, bbox, valid, box, domain, suction)


class FrameStream:
    """Callbacks run on the acquisition executor, including during RPC waits."""

    def __init__(self, node, region, frame_id, emit):
        self.region, self.frame_id, self.emit = region, frame_id, emit
        self.track = None
        # At most two seconds at 30 Hz, plus the two explicitly saved endpoints.
        self.rgb, self.depth, self.yolo = (deque(maxlen=60) for _ in range(3))
        for topic, kind, callback in ((RGB, Image, self.rgb.append), (DEPTH, Image, self.depth.append),
                                      (YOLO, YoloDetections, self.receive)):
            node.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def receive(self, msg):
        self.yolo.append(msg)
        if self.track and not self.track.failure:
            self._associate(msg)

    def _associate(self, msg):
        try:
            if (msg.image_width, msg.image_height) != self.region.image_size:
                raise ValueError('PICKUP_REGION_IMAGE_SIZE_MISMATCH')
            row = self.track.observe(msg)
        except ValueError as error:
            self.track.failure = str(error)
            row = dict(reason=str(error), stamp_ns=stamp_ns(msg), sequence=msg.frame_seq,
                       gap_ns=stamp_ns(msg)-self.track.last_stamp_ns,
                       targets=[list(map(int, d.bbox)) for d in msg.detections])
        self.emit(stage='association', **row)

    def join(self, box, domain, suction, spin, deadline, files):
        stamp = stamp_ns(box)
        matched = {}
        while monotonic() < deadline:
            for key, messages in [('rgb', self.rgb), ('depth', self.depth), ('yolo', self.yolo)]:
                if key in matched:
                    continue
                for msg in reversed(messages):
                    if stamp_ns(msg) == stamp:
                        matched[key] = msg
                        files[key+'.cdr'] = serialize_message(msg)
                        break
            if len(matched) == 3:
                if self.track is None:
                    self.track = Continuity(domain.instance_id, domain.generation,
                                            self.region.bbox, self.frame_id)
                    # Include every frame received while Detect/Retain/Evaluate were pending.
                    history = tuple(self.yolo)
                    start = next((i for i, msg in enumerate(history) if msg is matched['yolo']), None)
                    if start is None:
                        self.track.failure = 'CONTINUITY_GAP'
                        raise ValueError(self.track.failure)
                    for msg in history[start:]:
                        self._associate(msg)
                if self.track.failure:
                    raise ValueError(self.track.failure)
                return join_frame(**matched, region=self.region, frame_id=self.frame_id,
                                  box=box, domain=domain, suction=suction)
            spin()
        raise TimeoutError('SAME_FRAME_EVIDENCE_REQUIRED')


def retain_suction(rpc, request_id, detection, domain, deadline, files, *, policy_sha256=''):
    """Recheck a measured candidate against its frozen acquisition. No slot or pose request."""
    record = domain_from_message(domain)
    require_matching_detection(record, detection, generation=domain.generation,
                               contact_model_hash=domain.contact_model_hash)
    if not detection.suction_candidates:
        raise ValueError('NO_MEASURED_SUCTION')
    if any((c.header, c.instance_id, c.generation) != (domain.header, domain.instance_id, domain.generation)
           for c in detection.suction_candidates):
        raise ValueError('SUCTION_CANDIDATE_IDENTITY_MISMATCH')
    digest = domain.domain_sha256
    request = RetainSuctionObservationV2.Request(request_id=request_id, observation_id=digest,
        domain_sha256=digest, detection=detection, generation=domain.generation,
        expected_quality_policy_sha256=policy_sha256)
    files['retain_request.cdr'] = serialize_message(request)
    retained = rpc('/luggage/retain_suction_observation_v2', RetainSuctionObservationV2, request, deadline)
    files['retained.cdr'] = serialize_message(retained)
    if not retained.retained:
        raise ValueError(retained.reason or 'RETENTION_FAILED')
    binding = binding_from_message(retained.binding)
    if ((binding.request_id, binding.observation_id, binding.domain_sha256, binding.box_id,
         binding.generation, binding.stamp_ns, binding.contact_model_hash) !=
            (request_id, digest, digest, detection.id, domain.generation, stamp_ns(domain),
             domain.contact_model_hash) or not binding.retention_id
            or not valid_digest(binding.samples_sha256) or not valid_digest(binding.quality_policy_sha256)
            or policy_sha256 and binding.quality_policy_sha256 != policy_sha256):
        raise ValueError('RETENTION_MISMATCH')
    # Directed footprint containment is stricter than detector ranking. Test the
    # measured top centre and the original candidates in one bounded batch.
    points = [detection.top_surface_pose.position]
    points.extend(c.contact_pose.position for c in detection.suction_candidates[:7])
    basis = np.array([domain.u_axis_world, domain.v_axis_world])
    queries = [DirectedSuctionQueryV2(query_id=str(i),
               center_uv_top_m=(basis @ [p.x, p.y, p.z]).tolist()) for i, p in enumerate(points)]
    evaluation = EvaluateFrozenSuctionV2.Request(binding=retained.binding, detection=detection,
        queries=queries, max_refinements=3, budget_s=min(10., deadline-monotonic()))
    files['evaluate_request.cdr'] = serialize_message(evaluation)
    result = rpc('/luggage/evaluate_frozen_suction_v2', EvaluateFrozenSuctionV2, evaluation, deadline)
    files['evaluated.cdr'] = serialize_message(result)
    if (not result.success or result.header != domain.header or result.domain_sha256 != digest
            or result.samples_sha256 != binding.samples_sha256
            or result.quality_policy_sha256 != binding.quality_policy_sha256
            or len(result.contacts) != len(queries)
            or any(c.query_id != q.query_id or not np.array_equal(c.center_uv_top_m, q.center_uv_top_m)
                   or c.yaw_rad != q.yaw_rad for c, q in zip(result.contacts, queries))
            or not any(c.accepted for c in result.contacts)):
        reason = result.contacts[0].reason if result.contacts else result.reason
        raise ValueError('FROZEN_SUCTION_REJECTED:' + reason)
    return retained.binding
