#!/usr/bin/env python3
"""PR10 live RGB-D acceptance probe against the production pickup pipeline.

Run with the Newton world stationary at pickup_observe_sim (ROS_DOMAIN_ID=88,
ROS environment installed) while pickup_pipeline_node.py runs with --mirror
and pickup_mode=event. The probe only subscribes, listens to TF and sends
real ObservePickup goals; it never publishes synthetic data and never spawns
controllers.

Output layout:
  OUTPUT/hello.json            arrival identity {model_name, generation}
  OUTPUT/steps.jsonl           one record per probe step (append, accumulating)
  OUTPUT/evidence/<run>/request-N/  request.json, rgb.png, depth.png, overlay.png

Exit codes: 0 pass, 1 failed checks, 2 blocked (no arrival / graph not ready).
"""
import argparse
import json
import os
import sys
import threading
import time
import uuid
from collections import OrderedDict, deque
from pathlib import Path

import numpy as np

RAW_RGB = '/camera/color/image_raw'
RAW_DEPTH = '/camera/depth/image_raw'
RAW_RGB_INFO = '/camera/color/camera_info'
RAW_DEPTH_INFO = '/camera/depth/camera_info'
MIRROR_COLOR = '/luggage/preprocessed/camera/color/image'
MIRROR_DEPTH = '/luggage/preprocessed/camera/depth/image'
MIRROR_COLOR_INFO = '/luggage/preprocessed/camera/color/camera_info'
MIRROR_DEPTH_INFO = '/luggage/preprocessed/camera/depth/camera_info'
STATUS_TOPIC = '/luggage/preprocessed/status'
STATS_TOPIC = '/semantic_segmenter/stats_json'
WINDOW_TOPIC = '/luggage/pickup_window'
CURRENT_BOX_TOPIC = '/luggage/current_box'
INSTANCE_TOPIC = '/luggage/semantic/instance_mask'
MASK_TOPIC = '/luggage/semantic/mask'
YOLO_TOPIC = '/luggage/semantic/yolo_detections'
OBSERVE_ACTION = '/luggage_detector/observe_pickup'
WORLD_FRAME = 'world'
BASE_FRAME = 'elfin_base_link'

NEAR_MM = 260
MAX_MM = 3000
FRAME_W, FRAME_H = 640, 360
NOMINAL_HZ = 15.0


# ---------------------------------------------------------------- pure checks
def parse_arrival(payload):
    """{"model_name","generation"} from a /luggage/current_box JSON payload."""
    if not payload:
        return None
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    model_name = str(data.get('id') or '')
    try:
        generation = int(data.get('generation') or 0)
    except (TypeError, ValueError):
        return None
    if not model_name or generation <= 0:
        return None
    return {'model_name': model_name, 'generation': generation}


def image_problem(kind, s, expect=(FRAME_W, FRAME_H)):
    """Encoding, stride, dimension and payload-length contract for one stream."""
    if kind == 'rgb':
        encoding, stride = 'rgb8', s['width'] * 3
    else:
        encoding, stride = '16UC1', s['width'] * 2
    if s['encoding'] != encoding:
        return f'{kind} encoding {s["encoding"]} != {encoding}'
    if int(s['bigendian']) != 0:
        return f'{kind} is_bigendian != 0'
    if s['step'] < stride:
        return f'{kind} step {s["step"]} < {stride}'
    if (s['width'], s['height']) != expect:
        return f'{kind} dims {s["width"]}x{s["height"]} != {expect[0]}x{expect[1]}'
    if s['n_bytes'] < s['height'] * s['step']:
        return f'{kind} payload {s["n_bytes"]} < {s["height"] * s["step"]}'
    return None


def depth_content_problem(s):
    """16UC1 millimetre range: 0 = invalid/near-clipped, else [NEAR_MM, MAX_MM]."""
    if s.get('nonzero', 0) <= 0:
        return 'depth frame has no valid pixels'
    if s.get('min_mm', 0) < NEAR_MM:
        return f'depth min {s.get("min_mm")}mm below near clip {NEAR_MM}'
    if s.get('max_mm', 0) > MAX_MM:
        return f'depth max {s.get("max_mm")}mm above max clip {MAX_MM}'
    return None


def info_problem(s, expect=(FRAME_W, FRAME_H)):
    if (s['width'], s['height']) != expect:
        return f'camera_info dims {s["width"]}x{s["height"]} != {expect[0]}x{expect[1]}'
    k = s['k']
    if (len(k) != 9 or not np.isfinite(k).all() or min(k[0], k[4]) <= 0
            or not (0 <= k[2] < expect[0] and 0 <= k[5] < expect[1])
            or k[6:] != [0., 0., 1.]):
        return f'camera_info K invalid: {k}'
    return None


def continuity_problems(name, count, floor, max_gap_wall_sec, limit=1.0):
    problems = []
    if count < floor:
        problems.append(f'{name}: {count} frames < floor {floor}')
    if max_gap_wall_sec > limit:
        problems.append(
            f'{name}: {max_gap_wall_sec:.2f}s wall gap > {limit:.2f}s')
    return problems


def idle_problems(baseline_inference, stats_rows, semantic_counts,
                  clock_start_ns, clock_end_ns, streams):
    """Idle verdict: zero new inference, zero semantic products, clock alive."""
    problems = []
    for row in stats_rows:
        if row['inference_count'] > baseline_inference:
            problems.append(
                'inference during idle: count {} > baseline {} (stamp {})'.format(
                    row['inference_count'], baseline_inference, row.get('stamp')))
    for name, count in sorted(semantic_counts.items()):
        if count:
            problems.append(f'{count} {name} messages during idle')
    if clock_end_ns <= clock_start_ns:
        problems.append('/clock did not advance during idle')
    for name, (count, floor, gap) in streams.items():
        problems.extend(continuity_problems(name, count, floor, gap))
    return problems


def freshness_problems(row, lower_ns, accepted_ns, now_ns, max_age_ns):
    """Selected RGB and depth must be newer than the request bounds and co-stamped."""
    problems = []
    for field in ('rgb_stamp_ns', 'depth_stamp_ns'):
        stamp = row.get(field)
        if not isinstance(stamp, int) or stamp <= 0:
            problems.append(f'{field} missing')
            continue
        if stamp <= lower_ns:
            problems.append(f'{field} {stamp} <= request lower bound {lower_ns}')
        if accepted_ns and stamp <= accepted_ns:
            problems.append(f'{field} {stamp} <= accepted lower bound {accepted_ns}')
        if now_ns and now_ns - stamp > max_age_ns:
            problems.append(f'{field} age {(now_ns - stamp) / 1e9:.2f}s > {max_age_ns / 1e9:.2f}s')
    if row.get('rgb_stamp_ns') != row.get('depth_stamp_ns'):
        problems.append(
            f'rgb/depth not co-stamped: {row.get("rgb_stamp_ns")} vs {row.get("depth_stamp_ns")}')
    return problems


def pairing_problems(rgb_stamps, depth_stamps, rgb_info_stamps,
                     depth_info_stamps, mirror_stamps, selected_ns):
    """Exact-stamp presence across raw frames, both infos and mirror products."""
    problems = []
    labels = (('raw rgb', rgb_stamps), ('raw depth', depth_stamps),
              ('rgb camera_info', rgb_info_stamps), ('depth camera_info', depth_info_stamps),
              ('mirror color', mirror_stamps[0]), ('mirror depth', mirror_stamps[1]),
              ('mirror color info', mirror_stamps[2]), ('mirror depth info', mirror_stamps[3]))
    for name, stamps in labels:
        if selected_ns not in stamps:
            problems.append(f'selected stamp {selected_ns} absent from {name}')
    return problems


def identity_problems(row, arrival, request_id):
    problems = []
    if row.get('request_id') != request_id:
        problems.append(f'result request_id {row.get("request_id")} != {request_id}')
    if row.get('instance_id') != arrival['model_name']:
        problems.append(
            f'result instance {row.get("instance_id")} != arrival {arrival["model_name"]}')
    if int(row.get('generation') or 0) != arrival['generation']:
        problems.append(
            f'result generation {row.get("generation")} != arrival {arrival["generation"]}')
    epoch = row.get('camera_epoch')
    if not isinstance(epoch, int) or epoch < 0:
        problems.append(f'camera_epoch invalid: {epoch}')
    return problems


def detection_problems(row):
    """One usable pick per success: dimensions, top surface and suction evidence."""
    luggage = row.get('luggage') or []
    problems = []
    if len(luggage) != 1:
        return [f'{len(luggage)} DetectedLuggage entries in result']
    box = luggage[0]
    dims = (box.get('width'), box.get('depth'), box.get('height'))
    if not all(isinstance(v, (int, float)) and v > 0.01 for v in dims):
        problems.append(f'implausible dimensions {dims}')
    if not box.get('top_surface_valid'):
        problems.append('top_surface_valid false')
    if not box.get('suction_candidates'):
        problems.append('no suction candidates')
    if not box.get('height_valid'):
        problems.append('height not measured (height_valid false)')
    return problems


def retry_problems(first, second, elapsed_wall_sec, limit=5.0):
    """Same-ID retry must return the cached observation, not a new request."""
    problems = []
    if not second.get('success'):
        problems.append(f'retry failed: {second.get("reason")}')
    if second.get('observation_id') != first.get('observation_id'):
        problems.append(
            f'retry observation_id {second.get("observation_id")} != '
            f'{first.get("observation_id")}')
    if elapsed_wall_sec > limit:
        problems.append(f'retry took {elapsed_wall_sec:.2f}s (not served from cache)')
    return problems


def rejection_problems(case, row, expected_reason):
    problems = []
    if row.get('success'):
        problems.append(f'{case}: stale request succeeded')
    if row.get('reason') != expected_reason:
        problems.append(f'{case}: reason {row.get("reason")} != {expected_reason}')
    if row.get('observation_id'):
        problems.append(f'{case}: rejected request carries observation_id')
    return problems


def unique_observation_problems(rows):
    """Distinct requests must never share one observation (no slot reuse)."""
    seen = {}
    problems = []
    for row in rows:
        obs = row.get('observation_id')
        if not obs:
            continue
        other = seen.setdefault(obs, row.get('request_id'))
        if other != row.get('request_id'):
            problems.append(
                f'observation {obs} shared by {other} and {row.get("request_id")}')
    return problems


def window_change_problem(instance_id, generation, arrival):
    """Arrival identity must stay stable from request to result (camera restart
    or a new spawn invalidates any pending observation)."""
    if instance_id != arrival['model_name']:
        return (f'arrival model_name {arrival["model_name"]} changed to '
                f'{instance_id} mid-request')
    if generation != arrival['generation']:
        return (f'arrival generation {arrival["generation"]} changed to '
                f'{generation} mid-request')
    return None


# ------------------------------------------------------------------- runtime
def stamp_ns(stamp):
    return int(stamp.sec) * 10**9 + int(stamp.nanosec)


def image_summary(msg, with_content=False):
    s = dict(encoding=msg.encoding, width=int(msg.width), height=int(msg.height),
             step=int(msg.step), bigendian=int(msg.is_bigendian),
             n_bytes=len(msg.data), stamp_ns=stamp_ns(msg.header.stamp),
             frame_id=str(msg.header.frame_id))
    if with_content:
        pixels = np.frombuffer(msg.data, dtype=np.uint16)
        valid = pixels[pixels != 0]
        s.update(nonzero=int(valid.size),
                 min_mm=int(valid.min()) if valid.size else 0,
                 max_mm=int(valid.max()) if valid.size else 0)
    return s


def info_summary(msg):
    k = [float(v) for v in msg.k]
    return dict(stamp_ns=stamp_ns(msg.header.stamp), frame_id=str(msg.header.frame_id),
                width=int(msg.width), height=int(msg.height), k=k)


def pose_matrix(transform):
    from scipy.spatial.transform import Rotation
    t = transform.transform.translation
    r = transform.transform.rotation
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
    m[:3, 3] = (t.x, t.y, t.z)
    return m


def pose_dict(matrix):
    return dict(xyz=[float(v) for v in matrix[:3, 3]],
                mat=[[float(v) for v in row] for row in matrix[:3].tolist()])


class Probe:
    def __init__(self, output, args):
        self.output = output
        self.args = args
        self.run = time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:6]
        self.lock = threading.Lock()
        self.clock = deque(maxlen=8192)
        self.rgb = deque(maxlen=512)
        self.rgb_bytes = OrderedDict()
        self.depth = deque(maxlen=512)
        self.depth_bytes = OrderedDict()
        self.rgb_infos = OrderedDict()
        self.depth_infos = OrderedDict()
        self.mirror = {name: deque(maxlen=256) for name in
                       (MIRROR_COLOR, MIRROR_DEPTH, MIRROR_COLOR_INFO, MIRROR_DEPTH_INFO)}
        self.status = {}
        self.stats = deque(maxlen=128)
        self.window_events = deque(maxlen=32)
        self.instances = OrderedDict()
        self.counts = {MASK_TOPIC: 0, YOLO_TOPIC: 0}
        self.tf_counts = {'/tf': 0, '/tf_static': 0}
        self.rgb_count = 0
        self.depth_count = 0
        self.mirror_counts = {name: 0 for name in
                              (MIRROR_COLOR, MIRROR_DEPTH, MIRROR_COLOR_INFO, MIRROR_DEPTH_INFO)}
        self.arrival = None
        self.steps_path = output / 'steps.jsonl'

    # -- plumbing
    def step(self, kind, **fields):
        row = dict(schema=1, kind=kind, run=self.run,
                   wall_sec=time.time(), monotonic_ns=time.monotonic_ns())
        row.update(fields)
        with self.steps_path.open('a') as stream:
            stream.write(json.dumps(row, sort_keys=True) + '\n')
        return row

    def _keep_bytes(self, store, stamp, payload, keep=64):
        with self.lock:
            store[stamp] = payload
            while len(store) > keep:
                store.popitem(last=False)

    def subscribe_all(self, node):
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage
        from luggage_msgs.msg import YoloDetections

        def transient(depth=10):
            return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def sensor(depth=10):
            return QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)

        node.create_subscription(Clock, '/clock',
                                 lambda m: self._on_clock(stamp_ns(m.clock)), sensor(16))
        node.create_subscription(String, CURRENT_BOX_TOPIC,
                                 lambda m: self._on_arrival(m.data), transient())
        node.create_subscription(String, STATUS_TOPIC,
                                 lambda m: self._on_status(m.data), transient())
        node.create_subscription(String, STATS_TOPIC,
                                 lambda m: self._on_stats(m.data), transient())
        node.create_subscription(String, WINDOW_TOPIC,
                                 lambda m: self._on_window(m.data), transient(1))
        node.create_subscription(Image, RAW_RGB,
                                 lambda m: self._on_raw(m, 'rgb'), 15)
        node.create_subscription(Image, RAW_DEPTH,
                                 lambda m: self._on_raw(m, 'depth'), 15)
        node.create_subscription(CameraInfo, RAW_RGB_INFO,
                                 lambda m: self._keep('rgb_infos', info_summary(m)),
                                 transient(5))
        node.create_subscription(CameraInfo, RAW_DEPTH_INFO,
                                 lambda m: self._keep('depth_infos', info_summary(m)),
                                 transient(5))
        for topic in self.mirror:
            node.create_subscription(CameraInfo if 'camera_info' in topic else Image,
                                     topic, (lambda t: lambda m: self._on_mirror(t, m))(topic),
                                     15 if topic == MIRROR_DEPTH else sensor(30))
        node.create_subscription(Image, INSTANCE_TOPIC, self._on_instance, 15)
        node.create_subscription(Image, MASK_TOPIC,
                                 lambda m: self._bump(MASK_TOPIC), sensor())
        node.create_subscription(YoloDetections, YOLO_TOPIC,
                                 lambda m: self._bump(YOLO_TOPIC), sensor())
        node.create_subscription(TFMessage, '/tf',
                                 lambda m: self._bump('/tf'), sensor(64))
        node.create_subscription(TFMessage, '/tf_static',
                                 lambda m: self._bump('/tf_static'), transient(64))

    def _keep(self, store, value):
        with self.lock:
            bag = getattr(self, store)
            bag[value['stamp_ns']] = value
            while len(bag) > 64:
                bag.popitem(last=False)

    def _bump(self, name):
        with self.lock:
            if name in self.counts:
                self.counts[name] += 1
            else:
                self.tf_counts[name] += 1

    def _on_clock(self, ns):
        with self.lock:
            self.clock.append(ns)

    def _on_arrival(self, payload):
        parsed = parse_arrival(payload)
        with self.lock:
            if parsed:
                self.arrival = parsed

    def _on_status(self, payload):
        try:
            data = json.loads(payload)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.status = data

    def _on_stats(self, payload):
        try:
            data = json.loads(payload)
        except (TypeError, ValueError):
            return
        with self.lock:
            self.stats.append(dict(
                wall=time.monotonic_ns(), inference_count=int(data.get('inference_count', 0)),
                stamp=data.get('stamp'), backend=str(data.get('backend', '')),
                request_id=str(data.get('request_id', ''))))

    def _on_window(self, payload):
        try:
            data = json.loads(payload)
        except (TypeError, ValueError):
            data = {'raw': str(payload)}
        with self.lock:
            self.window_events.append(dict(
                wall=time.monotonic_ns(), payload=data))

    def _on_raw(self, msg, kind):
        s = image_summary(msg, with_content=(kind == 'depth'))
        s["received"] = time.monotonic()
        with self.lock:
            if kind == 'rgb':
                self.rgb.append(s)
                self.rgb_count += 1
            else:
                self.depth.append(s)
                self.depth_count += 1
        self._keep_bytes(self.rgb_bytes if kind == 'rgb' else self.depth_bytes,
                         s['stamp_ns'], (bytes(msg.data), s))

    def _on_mirror(self, topic, msg):
        s = info_summary(msg) if hasattr(msg, 'k') else image_summary(msg)
        s["received"] = time.monotonic()
        with self.lock:
            self.mirror[topic].append(s)
            self.mirror_counts[topic] += 1

    def _on_instance(self, msg):
        if (msg.encoding != "mono16" or msg.is_bigendian or msg.step != FRAME_W*2
                or (msg.width, msg.height) != (FRAME_W, FRAME_H)
                or len(msg.data) != msg.step*msg.height):
            return
        s = image_summary(msg)
        s["received"] = time.monotonic()
        with self.lock:
            self.instances[s['stamp_ns']] = bytes(msg.data)
            while len(self.instances) > 64:
                self.instances.popitem(last=False)

    # -- snapshots
    def snapshot(self):
        with self.lock:
            return dict(
                clock=list(self.clock), rgb=list(self.rgb), depth=list(self.depth),
                rgb_info_stamps=set(self.rgb_infos), depth_info_stamps=set(self.depth_infos),
                mirror={k: list(v) for k, v in self.mirror.items()},
                status=dict(self.status), stats=list(self.stats),
                windows=list(self.window_events), counts=dict(self.counts),
                instance_stamps=set(self.instances),
                arrival=dict(self.arrival) if self.arrival else None)


def wait_wall(seconds, tick=0.05):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        time.sleep(tick)


def matrix_at(buffer, target, source, when):
    """4x4 pose of `source` in `target`, exact stamp first, latest as fallback."""
    from rclpy.time import Time
    from tf2_ros import TransformException
    stamps = [when, Time()] if when is not None else [Time()]
    for index, stamp in enumerate(stamps):
        try:
            return pose_matrix(buffer.lookup_transform(target, source, stamp)), index == 0
        except (TransformException, ValueError):
            continue
    return None, False


def run(output, args):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from luggage_msgs.action import ObservePickup
    from tf2_ros import Buffer, TransformListener

    probe = Probe(output, args)
    rclpy.init()
    node = rclpy.create_node('newton_rgbd_probe', parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    client = ActionClient(node, ObservePickup, OBSERVE_ACTION,
                          callback_group=ReentrantCallbackGroup())
    probe.subscribe_all(node)
    probe.node = node
    probe.tf_buffer = tf_buffer
    exit_code = 0
    try:
        probe.step('start', argv=sys.argv, pid=os.getpid(),
                   domain=os.getenv('ROS_DOMAIN_ID'), ros_distro=os.getenv('ROS_DISTRO'),
                   rmw=os.getenv('RMW_IMPLEMENTATION'), output=str(output))
        arrival = phase_arrival(probe, node, tf_buffer)
        if arrival is None:
            return 2
        ready = phase_readiness(probe, node, tf_buffer)
        if not ready:
            return 2
        idle_row = phase_idle(probe, node)
        if idle_row['problems']:
            exit_code = 1
        results = []
        for index in range(1, args.requests + 1):
            row, ok = phase_request(probe, node, tf_buffer, client, index, arrival)
            results.append(row)
            if not ok:
                exit_code = 1
        problems = unique_observation_problems(results)
        for case, ok in (
                ('retry', phase_retry(probe, client, results[0], arrival)),
                ('stale_instance', phase_negative(
                    probe, client, arrival, 'DETECT_STALE_INSTANCE',
                    generation=arrival['generation'] + 1)),
                ('expired_window', phase_negative(
                    probe, client, arrival, 'DETECT_NO_CLOUD',
                    after_offset_ns=int(10e9), timeout_sec=3.0)),
                ('request_id_conflict', phase_conflict(probe, client, results[-1]))):
            if not ok:
                exit_code = 1
        if problems:
            exit_code = 1
        backend_ok = phase_backend(probe)
        if not backend_ok:
            exit_code = 1
        probe.step('summary', exit_code=exit_code,
                   problems=sorted(set(sum([r.get('problems', []) for r in results], []))),
                   unique_observation_problems=problems)
        print('PASS' if exit_code == 0 else 'FAIL', str(output))
        return exit_code
    finally:
        executor.shutdown()
        spin.join(timeout=5.)
        node.destroy_node()
        rclpy.try_shutdown()


def clock_ns(probe):
    snap = probe.snapshot()
    return snap['clock'][-1] if snap['clock'] else 0


def phase_arrival(probe, node, tf_buffer):
    deadline = time.monotonic() + probe.args.arrival_wait
    clock_seen = False
    while time.monotonic() < deadline:
        snap = probe.snapshot()
        if len(snap['clock']) >= 2 and snap['clock'][-1] > snap['clock'][0]:
            clock_seen = True
        if clock_seen and snap['arrival']:
            hello = dict(snap['arrival'], ros_ns=snap['clock'][-1],
                         wall_sec=time.time(), probe='newton_rgbd_probe', run=probe.run)
            (probe.output / 'hello.json').write_text(json.dumps(hello, indent=2) + '\n')
            probe.step('arrival', **hello)
            return snap['arrival']
        wait_wall(0.2)
    probe.step('arrival', blocked=True, clock_seen=clock_seen,
               problem='no /luggage/current_box arrival (or /clock dead) within '
                       f'{probe.args.arrival_wait}s')
    print('BLOCKED: no arrival on /luggage/current_box', file=sys.stderr)
    return None


def stream_ready(probe, snap):
    problems = []
    for name, rows in (('raw rgb', snap['rgb']), ('raw depth', snap['depth'])):
        if not rows:
            problems.append(f'{name}: no frames')
            continue
        bad = image_problem('rgb' if 'rgb' in name else 'depth', rows[-1])
        if bad:
            problems.append(f'{name}: {bad}')
    for name, bag in (('rgb camera_info', snap['rgb_info_stamps']),
                      ('depth camera_info', snap['depth_info_stamps'])):
        if not bag:
            problems.append(f'{name}: none received')
    rgb_stamps = {r['stamp_ns'] for r in snap['rgb']}
    depth_stamps = {r['stamp_ns'] for r in snap['depth']}
    common = sorted(rgb_stamps & depth_stamps & snap['rgb_info_stamps'] & snap['depth_info_stamps'])
    selected = common[-1] if common else 0
    if not common:
        problems.append('no quadruple (rgb+depth+both infos) exact-stamp pair')
    else:
        depth_row = next(r for r in snap['depth'] if r['stamp_ns'] == selected)
        bad = depth_content_problem(depth_row)
        if bad:
            problems.append(f'depth content: {bad}')
        for store, name in ((probe.rgb_infos, 'rgb camera_info'),
                            (probe.depth_infos, 'depth camera_info')):
            with probe.lock:
                info = store.get(selected)
            if info:
                bad = info_problem(info)
                if bad:
                    problems.append(f'{name}: {bad}')
            else:
                problems.append(f'{name}: missing at selected stamp')
    for topic, rows in snap['mirror'].items():
        if not rows:
            problems.append(f'mirror {topic}: no frames')
    if not snap['status']:
        problems.append('no /luggage/preprocessed/status payload')
    from rclpy.time import Time
    camera_frame = snap['rgb'][-1]['frame_id'] if snap['rgb'] else 'camera_color_optical_frame'
    when = Time(nanoseconds=selected) if selected else None
    cam, _ = matrix_at(probe.tf_buffer, WORLD_FRAME, camera_frame, when)
    if cam is None:
        problems.append('TF camera->world lookup failed')
    base, _ = matrix_at(probe.tf_buffer, BASE_FRAME, WORLD_FRAME, when)
    if base is None:
        problems.append('TF world->elfin_base_link lookup failed')
    for name, count in probe.tf_counts.items():
        if not count:
            problems.append(f'{name}: no messages')
    for topic in (RAW_RGB, RAW_DEPTH):
        subs = probe.node.count_subscribers(topic)
        if subs > 2:
            problems.append(f'{topic}: {subs} subscribers (expected preprocessor + probe only)')
    return problems, selected


def phase_readiness(probe, node, tf_buffer):
    deadline = time.monotonic() + probe.args.readiness_wait
    problems = ['waiting']
    selected = 0
    while time.monotonic() < deadline:
        snap = probe.snapshot()
        problems, selected = stream_ready(probe, snap)
        if not problems:
            break
        wait_wall(0.5)
    probe.step('readiness', ok=not problems, problems=problems,
               selected_stamp_ns=selected,
               camera_epoch=probe.snapshot()['status'].get('camera_epoch'),
               rollback_events=probe.snapshot()['status'].get('rollback_events'),
               pair_tolerance_sec=probe.snapshot()['status'].get('camera_pair_tolerance_sec'))
    if problems:
        print('BLOCKED: graph not ready: ' + '; '.join(problems[:6]), file=sys.stderr)
        return False
    return True


def phase_idle(probe, node):
    seconds = probe.args.idle_sec
    before = probe.snapshot()
    baseline = max((r['inference_count'] for r in before['stats']), default=0)
    with probe.lock:
        probe.counts[MASK_TOPIC] = 0
        probe.counts[YOLO_TOPIC] = 0
    wall_start = time.monotonic()
    clock_start = clock_ns(probe)
    wait_wall(seconds)
    after = probe.snapshot()
    wall_end = time.monotonic()
    floor = max(1, int(0.5 * NOMINAL_HZ * seconds))
    streams = {}
    with probe.lock:
        for label, bag, minimum in (
                ('raw rgb', probe.rgb, floor), ('raw depth', probe.depth, floor),
                ('mirror color', probe.mirror[MIRROR_COLOR], max(1, floor // 2))):
            ticks = [r['received'] for r in bag if wall_start <= r['received'] <= wall_end]
            gap = max(np.diff([wall_start, *ticks, wall_end]))
            streams[label] = (len(ticks), minimum, gap)
    stats_rows = [r for r in after['stats'] if r['wall'] >= int(wall_start * 1e9)]
    problems = idle_problems(baseline, stats_rows,
                             {k: v for k, v in after['counts'].items()},
                             clock_start, clock_ns(probe), streams)
    row = probe.step('idle', seconds=seconds, baseline_inference=baseline,
                     inference_after=max((r['inference_count'] for r in after['stats']), default=0),
                     rgb_delta=streams['raw rgb'][0], depth_delta=streams['raw depth'][0],
                     clock_start_ns=clock_start, clock_end_ns=clock_ns(probe),
                     ok=not problems, problems=problems)
    return row


def send_goal(probe, client, arrival, request_id, *, generation=None,
              after_offset_ns=0, timeout_sec=None, lower=None):
    from luggage_msgs.action import ObservePickup
    goal = ObservePickup.Goal()
    goal.request_id = request_id
    goal.instance_id = arrival['model_name']
    goal.generation = arrival['generation'] if generation is None else generation
    goal.after_stamp_ns = clock_ns(probe) + after_offset_ns if lower is None else lower
    goal.timeout_sec = probe.args.request_timeout if timeout_sec is None else timeout_sec
    sent = dict(monotonic_ns=time.monotonic_ns(), ros_ns=goal.after_stamp_ns - after_offset_ns,
                after_stamp_ns=goal.after_stamp_ns, timeout_sec=goal.timeout_sec)
    feedback = {}

    def on_feedback(msg):
        feedback['frames_seen'] = msg.feedback.frames_seen

    future = client.send_goal_async(goal, feedback_callback=on_feedback)
    deadline = time.monotonic() + 10.0
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not future.done():
        return dict(success=False, reason='PROBE_ACK_TIMEOUT', request_id=request_id), sent, feedback
    handle = future.result()
    if not handle.accepted:
        return dict(success=False, reason='GOAL_REJECTED', request_id=request_id), sent, feedback
    result_future = handle.get_result_async()
    limit = sent['monotonic_ns'] + int((goal.timeout_sec + 15.0) * 1e9)
    while not result_future.done() and time.monotonic_ns() < limit:
        time.sleep(0.05)
    if not result_future.done():
        return dict(success=False, reason='PROBE_TIMEOUT', request_id=request_id), sent, feedback
    response = result_future.result()
    from rosidl_runtime_py.convert import message_to_ordereddict
    result = response.result
    row = dict(success=bool(result.success), reason=str(result.reason),
               request_id=str(result.request_id), observation_id=str(result.observation_id),
               camera_epoch=int(result.camera_epoch), rgb_stamp_ns=int(result.rgb_stamp_ns),
               depth_stamp_ns=int(result.depth_stamp_ns),
               luggage=[dict(id=b.id, pose=dict(x=b.pose.position.x, y=b.pose.position.y,
                                                z=b.pose.position.z,
                                                qx=b.pose.orientation.x, qy=b.pose.orientation.y,
                                                qz=b.pose.orientation.z, qw=b.pose.orientation.w),
                              width=b.width, height=b.height, depth=b.depth,
                              yaw_valid=b.yaw_valid, aspect_ratio=b.aspect_ratio,
                              top_surface_valid=b.top_surface_valid,
                              top_surface_confidence=b.top_surface_confidence,
                              height_valid=b.height_valid, height_source=b.height_source,
                              suction_candidates=[message_to_ordereddict(c)
                                                  for c in b.suction_candidates])
                        for b in result.luggage])
    return row, sent, feedback


def window_for(probe, request_id, start_wall):
    with probe.lock:
        for event in probe.window_events:
            if event['wall'] < start_wall:
                continue
            payload = event['payload']
            if payload.get('request_id') == request_id:
                return payload
    return {}


def phase_request(probe, node, tf_buffer, client, index, arrival):
    request_id = f'pr10-{probe.run}-{index}'
    before = probe.snapshot()
    baseline_inference = max((r['inference_count'] for r in before['stats']), default=0)
    with probe.lock:
        probe.counts[MASK_TOPIC] = 0
        probe.counts[YOLO_TOPIC] = 0
    start_wall = time.monotonic_ns()
    row, sent, feedback = send_goal(probe, client, arrival, request_id)
    elapsed_ms = (time.monotonic_ns() - start_wall) / 1e6
    window = window_for(probe, request_id, start_wall - int(1e8))
    problems = []
    evidence_dir = probe.output / 'evidence' / probe.run / f'request-{index}'
    if row.get('success'):
        if not window:
            problems.append("missing active detector window")
        row.update(instance_id=window.get('instance_id'), generation=window.get('generation'))
        accepted_ns = window.get('after_ns', 0)
        lower_ns = max(sent['after_stamp_ns'], accepted_ns or 0)
        problems.extend(identity_problems(row, arrival, request_id))
        problems.extend(freshness_problems(
            row, lower_ns, accepted_ns, clock_ns(probe), int(probe.args.max_frame_age * 1e9)))
        selected = row['rgb_stamp_ns']
        with probe.lock:
            rgb_stamps = {r['stamp_ns'] for r in probe.rgb}
            depth_stamps = {r['stamp_ns'] for r in probe.depth}
            rgb_info = dict(probe.rgb_infos)
            depth_info = dict(probe.depth_infos)
            mirrors = {k: {r['stamp_ns'] for r in v} for k, v in probe.mirror.items()}
            instance_bytes = {selected: probe.instances.get(selected)}
        problems.extend(pairing_problems(
            rgb_stamps, depth_stamps, set(rgb_info), set(depth_info),
            (mirrors[MIRROR_COLOR], mirrors[MIRROR_DEPTH],
             mirrors[MIRROR_COLOR_INFO], mirrors[MIRROR_DEPTH_INFO]), selected))
        stats_rows = [r for r in probe.snapshot()['stats']
                      if r['request_id'] == request_id]
        if not stats_rows:
            problems.append('no segmenter stats row tagged with this request_id')
        if feedback.get('frames_seen', 0) < 1:
            problems.append('no observation feedback frames')
        problems.extend(detection_problems(row))
        for box in row['luggage']:
            for candidate in box['suction_candidates']:
                stamp = candidate['header']['stamp']
                if (candidate['instance_id'] != row['instance_id']
                        or candidate['generation'] != row['generation']
                        or stamp['sec'] * 10**9 + stamp['nanosec'] != selected):
                    problems.append('suction candidate does not match the selected observation')
        evidence_dir.mkdir(parents=True, exist_ok=True)
        problems.extend(save_evidence(
            probe, evidence_dir, row, rgb_stamps, rgb_info, depth_info,
            instance_bytes, tf_buffer, node))
    else:
        problems.append(f'request failed: {row.get("reason")}')
    record = dict(schema=1, run=probe.run, index=index, request_id=request_id,
                  started_ns=sent['monotonic_ns'],
                  finished_ns=sent['monotonic_ns'] + int(elapsed_ms * 1e6),
                  elapsed_ms=round(elapsed_ms, 1),
                  instance_id=arrival['model_name'], generation=arrival['generation'],
                  source_lower_bound_ns=sent['after_stamp_ns'],
                  window_after_ns=window.get('after_ns'),
                  window_deadline_ns=window.get('deadline_ns'),
                  frames_seen=feedback.get('frames_seen', 0),
                  inference_before=baseline_inference,
                  inference_during=max((r['inference_count'] for r in probe.snapshot()['stats']),
                                       default=0) - baseline_inference,
                  masks_during=probe.snapshot()['counts'][MASK_TOPIC],
                  yolo_during=probe.snapshot()['counts'][YOLO_TOPIC],
                  ok=not problems, problems=problems,
                  **{k: v for k, v in row.items() if k not in ('luggage', 'request_id', 'instance_id', 'generation')},
                  luggage=row.get('luggage', []))
    evidence_dir.mkdir(parents=True, exist_ok=True)
    (evidence_dir / 'request.json').write_text(
        json.dumps(record, indent=2, sort_keys=True) + '\n')
    probe.step('request', **record)
    return record, not problems


def save_evidence(probe, evidence_dir, row, rgb_stamps, rgb_info, depth_info,
                  instance_bytes, tf_buffer, node):
    import cv2
    import numpy as np
    from rclpy.time import Time
    problems = []
    selected = row['rgb_stamp_ns']
    rgb_entry = probe.rgb_bytes.get(selected)
    depth_entry = probe.depth_bytes.get(selected)
    if rgb_entry is None or depth_entry is None:
        return [f'selected frame {selected} no longer buffered (ring too short)']
    info = dict(color=rgb_info.get(selected), depth=depth_info.get(selected))
    summary = rgb_entry[1]
    s = np.frombuffer(rgb_entry[0], dtype=np.uint8).reshape(
        summary['height'], summary['width'], 3)
    cv2.imwrite(str(evidence_dir / 'rgb.png'), cv2.cvtColor(s, cv2.COLOR_RGB2BGR))
    d = np.frombuffer(depth_entry[0], dtype=np.uint16).reshape(
        depth_entry[1]['height'], depth_entry[1]['width'])
    cv2.imwrite(str(evidence_dir / 'depth.png'), d)
    if instance_bytes.get(selected) is None:
        problems.append('no co-stamped instance mask for selected frame')
    else:
        mask = np.frombuffer(instance_bytes[selected], dtype='<u2').reshape(FRAME_H, FRAME_W)
        if not np.any(mask):
            problems.append('empty instance mask for selected frame')
        overlay = cv2.cvtColor(s, cv2.COLOR_RGB2BGR)
        overlay[mask != 0] = .55 * overlay[mask != 0] + .45 * np.array([60, 220, 120])
        if not (cv2.imwrite(str(evidence_dir / 'instance.png'), mask)
                and cv2.imwrite(str(evidence_dir / 'overlay.png'), overlay)):
            problems.append('failed to save selected mask and overlay')
    if info:
        (evidence_dir / 'camera_info.json').write_text(json.dumps(info, indent=2) + '\n')
    box = (row.get('luggage') or [{}])[0]
    pose = box.get('pose') or {}
    stamp = Time(nanoseconds=selected)
    world, _ = matrix_at(tf_buffer, WORLD_FRAME, summary['frame_id'], stamp)
    base, exact = matrix_at(tf_buffer, BASE_FRAME, WORLD_FRAME, stamp)
    (evidence_dir / 'poses.json').write_text(json.dumps(dict(
        camera_frame=summary['frame_id'], world_pose=pose,
        camera_in_world=pose_dict(world) if world is not None else None,
        base_frame=BASE_FRAME, base_pose_of_world=pose_dict(base) if base is not None else None,
        tf_at_selected_stamp=exact), indent=2) + '\n')
    if world is None or base is None:
        problems.append('TF pose evidence incomplete')
    return problems


def phase_retry(probe, client, first, arrival):
    request_id = first['request_id']
    start = time.monotonic()
    row, sent, feedback = send_goal(probe, client, arrival, request_id, lower=first["source_lower_bound_ns"])
    elapsed = time.monotonic() - start
    problems = retry_problems(first, row, elapsed)
    probe.step('retry_same_id', request_id=request_id, elapsed_sec=round(elapsed, 2),
               ok=not problems, problems=problems,
               observation_id=row.get('observation_id'))
    return not problems


def phase_negative(probe, client, arrival, expected_reason, generation=None,
                   after_offset_ns=0, timeout_sec=None):
    case = expected_reason.lower()
    request_id = f'pr10-{probe.run}-{case}'
    row, sent, feedback = send_goal(probe, client, arrival, request_id,
                                    generation=generation,
                                    after_offset_ns=after_offset_ns,
                                    timeout_sec=timeout_sec)
    problems = rejection_problems(case, row, expected_reason)
    probe.step('negative', case=case, request_id=request_id, ok=not problems,
               problems=problems, reason=row.get('reason'))
    return not problems


def phase_conflict(probe, client, first):
    request_id = first['request_id']
    row, sent, feedback = send_goal(probe, client,
                                    {'model_name': first['instance_id'],
                                     'generation': first['generation']},
                                    request_id, timeout_sec=min(1.0, probe.args.request_timeout))
    problems = rejection_problems('request_id_conflict', row, 'REQUEST_ID_CONFLICT')
    probe.step('negative', case='request_id_conflict', request_id=request_id,
               ok=not problems, problems=problems, reason=row.get('reason'))
    return not problems


def phase_backend(probe):
    rows = probe.snapshot()['stats']
    backends = sorted({r['backend'] for r in rows if r['backend']})
    problems = []
    if not backends:
        problems.append('no segmenter stats observed')
    for backend in backends:
        if backend.startswith('stub'):
            problems.append(f'stub backend active: {backend}')
        elif not backend.startswith('bbox_fill:'):
            problems.append(f'unexpected backend: {backend}')
    probe.step('backend', backends=backends, ok=not problems, problems=problems)
    return not problems


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='fresh evidence output directory '
                        '(never the running world\'s output)')
    parser.add_argument('--idle-sec', type=float, default=10.0)
    parser.add_argument('--requests', type=int, default=3)
    parser.add_argument('--request-timeout', type=float, default=20.0)
    parser.add_argument('--arrival-wait', type=float, default=120.0)
    parser.add_argument('--readiness-wait', type=float, default=60.0)
    parser.add_argument('--max-frame-age', type=float, default=8.0,
                        help='cloud_max_age_sec effective value of the pipeline')
    parser.add_argument('--use-sim-time', action='store_true', default=True,
                        help='follow /clock (default; accepted for CLI symmetry)')
    from rclpy.utilities import remove_ros_args
    args = parser.parse_args(remove_ros_args(args=sys.argv[1:]))
    if args.output.exists() and any(
            (args.output / name).exists() for name in ('hello.json', 'steps.jsonl')):
        parser.error(f'{args.output} is not fresh: hello.json or steps.jsonl already '
                     'present (a world output dir also has hello.json); use a new directory')
    args.output.mkdir(parents=True, exist_ok=True)
    sys.exit(run(args.output.resolve(), args))


if __name__ == '__main__':
    main()
