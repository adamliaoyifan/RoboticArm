"""Offline G10 capture index. TF checks FK but never supplies missing joints."""
import argparse
from bisect import bisect_left
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rosbag2_py as rb
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_py import BufferCore, TransformException

from luggage_planning.motion.offline_ik import JOINTS, Urdf

BASE, END = 'elfin_base_link', 'elfin_end_link'
CAMERA, LIDAR = 'd555_color_optical_frame', 'livox_frame'
DEPTH = '/camera/d555/aligned_depth_to_color/image_raw'
INFO = '/camera/d555/aligned_depth_to_color/camera_info'
CLOUD = '/livox/lidar'
TYPES = {DEPTH: Image, CLOUD: PointCloud2, INFO: CameraInfo, '/joint_states': JointState,
         '/elfin/cps_telemetry': String, '/robot_description': String,
         '/tf': TFMessage, '/tf_static': TFMessage}
MAX_GAP_NS = 50_000_000
# Frozen A capture and ordered legacy depth keys (little-endian int64 ns).
BAG_SHA = '276f4d2fd2e0f17143fe8870b21201c1a18cea790fda16033974dcec17af756c'
KEY_SHA = 'ccb3825ffe96c896e2f723a520c7fe66782921d819f01dfceecd215b7363fdac'
# Half-open slices from g10-pink-calibration-20261215/extract.log.
SLICES = [(0, 269), (457, 471), (621, 635), (638, 651), (774, 800), (805, 818),
          (865, 875), (879, 889), (894, 902), (908, 917), (960, 972), (973, 1000),
          (1003, 1030), (1033, 1056), (1061, 1072), (1176, 1192), (1196, 1208),
          (1281, 1295), (1326, 1335), (1345, 1383), (1383, 1421)]


def ordered(names, positions):
    if len(names) != len(positions) or any(names.count(n) != 1 for n in JOINTS):
        return None, 'missing_axis'
    q = np.array([positions[names.index(n)] for n in JOINTS])
    if not np.isfinite(q).all() or np.any(np.abs(q) > 2*np.pi):
        return None, 'invalid_radians'
    return q, None


class JointIndex:
    """Keep invalid samples as barriers. Never sort across a clock reset."""

    def __init__(self, samples):
        self.times, self.values, self.errors = [], [], []
        self.reset = False
        self.unwrapped = []
        for stamp, names, positions in samples:
            q, error = ordered(names, positions)
            if self.times and stamp < self.times[-1]:
                self.reset = True
                return
            if self.times and stamp == self.times[-1]:
                if error or not np.array_equal(q, self.values[-1]):
                    self.errors[-1] = 'conflict'
                continue
            angle = q
            if (not error and self.times and not self.errors[-1]
                    and stamp - self.times[-1] <= MAX_GAP_NS):
                angle = np.unwrap([self.unwrapped[-1], q], axis=0)[1]
            self.unwrapped.append(angle)
            self.times.append(stamp)
            self.values.append(q)
            self.errors.append(error)

    def at(self, stamp):
        row = dict(left_ns=None, right_ns=None, joints=None, reason=None)
        if self.reset:
            return dict(row, reason='clock_reset')
        times = self.times
        right = bisect_left(times, stamp)
        left = right if right < len(times) and times[right] == stamp else right - 1
        if left >= 0:
            row['left_ns'] = times[left]
        if right < len(times):
            row['right_ns'] = times[right]
        if left < 0 or right == len(times):
            return dict(row, reason='missing_left' if left < 0 else 'missing_right')
        error = self.errors[left] or self.errors[right]
        if error:
            return dict(row, reason=error)
        span = times[right] - times[left]
        row.update(left_rad=self.values[left].tolist(), right_rad=self.values[right].tolist())
        if span > MAX_GAP_NS:
            return dict(row, reason='gap')
        q = self.unwrapped[left]
        if span:
            q = q + (self.unwrapped[right] - q) * ((stamp - times[left]) / span)
        return dict(row, joints=q.tolist())


def base_fk(xml):
    model = Urdf(xml)
    base, end = model.path_to(BASE), model.path_to(END)
    active = [n for n in end if model.joints[n]['type'] != 'fixed']
    if (not base or end[:len(base)] != base or active != JOINTS
            or any(model.joints[n]['type'] != 'revolute' for n in active)
            or any(n in active for n in base)):
        raise ValueError('invalid world/base/EOF path')
    base_from_world = np.linalg.inv(model.tcp([], base))
    return lambda q: base_from_world @ model.tcp(q, end)


def transform(tf, parent, child, stamp=0):
    tr = tf.lookup_transform_core(parent, child, Time(nanoseconds=stamp)).transform
    p, q = tr.translation, tr.rotation
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    matrix[:3, 3] = [p.x, p.y, p.z]
    return matrix


def read_capture(bag):
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(bag), storage_id='mcap'), rb.ConverterOptions('', ''))
    reader.set_filter(rb.StorageFilter(topics=list(TYPES)))
    duration = reader.get_metadata().duration.nanoseconds
    tf = BufferCore(Duration(nanoseconds=duration))
    models, samples, frames = [], [], []
    measured, calibration = set(), set()
    info, counts = Counter(), Counter()
    ok = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, TYPES[topic])
        counts[topic] += 1
        if topic == '/robot_description':
            models.append(msg.data)
        elif topic == '/elfin/cps_telemetry':
            cps = json.loads(msg.data)
            if cps['sample_ok']['acs'] is True:
                ok += 1
                measured.add(tuple(cps['joint_motion']['q_rad']))
        elif topic in ('/tf', '/tf_static'):
            insert = tf.set_transform if topic == '/tf' else tf.set_transform_static
            for tr in msg.transforms:
                insert(tr, 'bag')
        else:
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if topic == '/joint_states':
                samples.append((stamp, msg.name, msg.position))
                continue
            expected = LIDAR if topic == CLOUD else CAMERA
            if msg.header.frame_id != expected or stamp <= 0:
                raise ValueError((topic, stamp, msg.header.frame_id))
            if topic == INFO:
                info[stamp] += 1
                calibration.add((tuple(msg.k), tuple(msg.d)))
            else:
                frames.append((topic, stamp))
    xml, = models
    (k, d), = calibration
    index = JointIndex(samples)
    matched = sum(q is not None and tuple(q) in measured for q in index.values)
    summary = dict(counts=counts, duration_s=duration/1e9, K=k, D=d, cps_acs_ok=ok,
                   cps_value_matches=matched, cps_time='unavailable; value membership only',
                   model_sha256=sha256(xml.encode()).hexdigest(), joint_names=JOINTS,
                   T_EOF_camera=transform(tf, END, CAMERA).tolist(),
                   T_EOF_lidar=transform(tf, END, LIDAR).tolist(),
                   T_base_container=transform(tf, BASE, 'container_link').tolist())
    return summary, index, frames, info, tf, base_fk(xml)


def frozen_windows(frames, info, tf):
    keys = []
    for topic, stamp in frames:
        if topic == DEPTH and info[stamp] == 1:
            try:
                tf.lookup_transform_core('container_link', CAMERA, Time(nanoseconds=stamp))
            except TransformException:
                continue
            keys.append(stamp)
    keys.sort()
    if sha256(np.asarray(keys, dtype='<i8').tobytes()).hexdigest() != KEY_SHA:
        raise ValueError('legacy depth keys changed')
    return set(keys), [(i, keys[i], keys[j-1]) for i, j in SLICES]


def replay(bag, out):
    start = time.monotonic()
    path, = bag.glob('*.mcap')
    digest = sha256()
    with path.open('rb') as stream:
        while block := stream.read(4 << 20):
            digest.update(block)
    if digest.hexdigest() != BAG_SHA:
        raise ValueError('wrong G10 capture')
    summary, index, frames, info, tf, fk = read_capture(bag)
    keys, windows = frozen_windows(frames, info, tf)
    summary.update(windows=windows, legacy_depth=len(keys), bag_sha256=BAG_SHA,
                   legacy_keys_sha256=KEY_SHA, read_s=time.monotonic()-start)
    results = {'depth': Counter(), 'lidar': Counter()}
    coverage = Counter()
    errors = []
    out.mkdir(parents=True, exist_ok=True)
    with (out/'frames.jsonl').open('x') as stream:
        for topic, stamp in frames:
            sensor = 'depth' if topic == DEPTH else 'lidar'
            window = next((i for i, lo, hi in windows if lo <= stamp <= hi), None)
            row = index.at(stamp)
            if not row['reason'] and (topic == CLOUD or stamp in keys):
                coverage[sensor] += 1
            if topic == DEPTH and info[stamp] != 1:
                row['reason'] = 'missing_or_ambiguous_info'
            row.update(topic=topic, stamp_ns=stamp, sensor=sensor, window=window,
                       model_sha256=summary['model_sha256'], T_base_EOF=None)
            results[sensor][row['reason'] or 'accepted'] += 1
            if not row['reason']:
                pose = fk(row['joints'])
                row['T_base_EOF'] = pose.tolist()
                if window is not None:
                    ref = transform(tf, BASE, END, stamp)
                    delta = np.linalg.inv(ref) @ pose
                    mm = np.linalg.norm(delta[:3, 3])*1000
                    deg = np.rad2deg(Rotation.from_matrix(delta[:3, :3]).magnitude())
                    row.update(tf_mm=mm, tf_deg=deg)
                    errors.append((mm, deg))
            stream.write(json.dumps(row, allow_nan=False)+'\n')
    elapsed = time.monotonic()-start
    mm, deg = np.percentile(errors, 95, axis=0) if errors else (None, None)
    passed = (coverage == {'depth': 1410, 'lidar': 893}
              and sum(results['depth'].values()) == summary['counts'][DEPTH] == 1434
              and sum(results['lidar'].values()) == summary['counts'][CLOUD] == 905
              and len(errors) >= 100 and mm <= 2 and deg <= 0.2 and elapsed <= summary['duration_s']
              and summary['cps_value_matches'] == summary['counts']['/joint_states'] == 4793
              and summary['cps_acs_ok'] == summary['counts']['/elfin/cps_telemetry'] == 4795)
    summary.update(frames_sha256=sha256((out/'frames.jsonl').read_bytes()).hexdigest(),
                   results=results, coverage=coverage, elapsed_s=elapsed,
                   tf_samples=len(errors), p95_mm=mm, p95_deg=deg, passed=bool(passed))
    (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    if not passed:
        raise SystemExit('FK verification failed, see summary.json')


REGIONS_SHA = "40584382453bbdcb204ec9fdc9ed19b72650ff761da5e68c5a8366f923054d5a"


def fit_inputs(args):
    """Bind the G10 evaluation labels to original acquisition keys, never row numbers."""
    from luggage_description.sensor_extrinsics import load_profile
    from luggage_perception.eval.eof_fit import evaluate
    import warnings

    source, out = args.input, args.out
    summary = json.loads((source / "summary.json").read_text())
    frames = (source / "frames.jsonl").read_bytes()
    if (
        not summary["passed"]
        or summary["bag_sha256"] != BAG_SHA
        or sha256(frames).hexdigest() != summary["frames_sha256"]
    ):
        raise ValueError("E01 incomplete or modified")
    (path,) = args.bag.glob("*.mcap")
    digest = sha256()
    with path.open("rb") as stream:
        while block := stream.read(4 << 20):
            digest.update(block)
    if digest.hexdigest() != BAG_SHA:
        raise ValueError("capture mismatch")
    profile_path = args.profile or source.parent / "E02" / "recorded.yaml"
    config = json.loads(profile_path.read_text())
    base = load_profile(profile_path, source_sha256=config["source_sha256"])
    if (
        config["scope"] != "recorded"
        or config["validity"]["K"] != summary["K"]
        or config["validity"]["model_sha256"] != summary["model_sha256"]
        or config["validity"]["bag_sha256"] != BAG_SHA
        or any(
            not np.allclose(base.transform(k), summary["T_EOF_" + k], rtol=0, atol=1e-10)
            for k in ("camera", "lidar")
        )
    ):
        raise ValueError("E02 must match the original capture")
    labels = json.loads(args.regions.read_text())
    windows = {i: (a, b) for i, a, b in summary["windows"]}
    if sha256(args.regions.read_bytes()).hexdigest() != REGIONS_SHA:
        raise ValueError("evaluation labels changed")
    ids = [labels["floor"], *labels["features"], *labels["pickup"], *labels["transfer"]]
    if len(ids) != len(set(ids)) or labels["frame"] != "container_link":
        raise ValueError("split overlap or wrong frame")
    for i in ids:
        with np.load(args.windows / f"{i}.npz") as archive:
            times = archive["stamps"]
            if (int(times[0]), int(times[-1])) != windows[i]:
                raise ValueError("window time mismatch")
    out.mkdir(parents=True)
    labels.update(
        windows=windows, frames_sha256=summary["frames_sha256"], profile=base.profile_sha256
    )
    (out / "split.json").write_text(json.dumps(labels, indent=2))
    poses = {}
    for row in map(json.loads, frames.splitlines()):
        i, s = row["window"], row["stamp_ns"]
        if i not in ids or row["reason"]:
            continue
        if (
            row["topic"] == CLOUD
            and not windows[i][0] + 100_000_000 <= s < windows[i][1] - 100_000_000
        ):
            continue
        poses[row["topic"], s] = i, np.linalg.inv(summary["T_base_container"]) @ row["T_base_EOF"]
    reader = rb.SequentialReader()
    reader.open(
        rb.StorageOptions(uri=str(args.bag), storage_id="mcap"), rb.ConverterOptions("", "")
    )
    reader.set_filter(rb.StorageFilter(topics=[DEPTH, CLOUD]))
    depth = {i: [] for i in ids}
    scans = {i: [] for i in ids}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, TYPES[topic])
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (topic, stamp) not in poses:
            continue
        i, pose = poses.pop((topic, stamp))
        if topic == DEPTH:
            if msg.encoding != "16UC1" or msg.is_bigendian or msg.step != msg.width * 2:
                raise ValueError("invalid aligned depth")
            image = np.frombuffer(msg.data, "<u2").reshape(msg.height, msg.width)
            depth[i].append((stamp, pose @ base.transform("camera"), image))
        else:
            if (
                msg.is_bigendian
                or msg.height != 1
                or [(f.name, f.offset, f.datatype) for f in msg.fields[:3]]
                != [("x", 0, 7), ("y", 4, 7), ("z", 8, 7)]
            ):
                raise ValueError("invalid Livox XYZ")
            xyz = np.ndarray(
                (msg.width, 3), dtype="<f4", buffer=msg.data, strides=(msg.point_step, 4)
            )
            xyz = xyz[np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) > 0.15)]
            T = pose @ base.transform("lidar")
            scans[i].append(xyz @ T[:3, :3].T + T[:3, 3])
    if poses:
        raise ValueError("incomplete replay")
    K = np.array(summary["K"]).reshape(3, 3)
    for i in ids:
        # A representative measurement per pixel retains its own capture pose.
        stamps, transforms, images = zip(*sorted(depth.pop(i)))
        stack = np.array(images, dtype=np.float32)
        stack[stack == 0] = np.nan
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            med = np.nanmedian(stack, axis=0)
        v, u = np.where(np.isfinite(stack).sum(axis=0) >= len(stack) / 2)
        pick = np.nanargmin(abs(stack[:, v, u] - med[v, u]), axis=0)
        rays = np.column_stack([u, v, np.ones(len(u))]) @ np.linalg.inv(K).T
        points = rays * stack[pick, v, u, None] * 0.001
        lidar = np.concatenate(scans.pop(i))
        # Apply the fixed field of view once, before comparing variants.
        T = transforms[0]
        camera = (lidar - T[:3, 3]) @ T[:3, :3]
        uv = camera @ K.T
        uv = uv[:, :2] / np.maximum(uv[:, 2:], 1e-9)
        visible = ((uv >= -40) & (uv < np.array(med.shape[::-1]) + 40)).all(axis=1)
        visible &= (camera[:, 2] > 0.1) & (camera[:, 2] < 4)
        np.savez(
            out / f"input{i}.npz",
            xyz=points,
            index=pick,
            poses=transforms,
            stamps=stamps,
            lidar=lidar[visible],
        )
    evaluate(out, base)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--fit", action="store_true")
    for opt in ("input", "windows", "profile"):
        parser.add_argument("--" + opt, type=Path)
    parser.add_argument(
        "--regions",
        type=Path,
        default=Path(__file__).resolve().parents[2]
        / "src/luggage_perception/test/eval/g10_regions.json",
    )
    args = parser.parse_args()
    if args.fit:
        if not args.input or not args.windows:
            parser.error("--fit requires --input and --windows")
        return fit_inputs(args)
    replay(args.bag, args.out)


if __name__ == "__main__":
    main()
