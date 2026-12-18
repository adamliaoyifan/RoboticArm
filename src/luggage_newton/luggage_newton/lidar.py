"""Newton Mid-360 LiDAR source (PR11).

Data shape: each 10 Hz frame is one stratum of the dense virtual 720x128
sphere that the Gazebo path bridges onto /livox/sim_raw_points. Dense ray i
acquires at offset tau_i = ((i+0.5)/N) * period inside the 100 ms window
(row-major order, azimuth sweeping fastest). .step(state) amortizes casting:
each measured 5/10 ms interval traces the rays whose tau falls inside it,
through the caller-provided scene.scan(state, rays), at a state interpolated
between the two bracketing measured frames (position lerp, xyzw quaternion
slerp, twist/q/dq lerp; stream scalars copied from the left frame; the
optional base_fk dict of link-name to 4x4 transform is interpolated at the
same midpoint with batched scipy quaternion slerp per link). Point
timestamps are the exact cast times, so downstream FK deskew sees geometry
consistent with the pose used to trace it.

Wire layout matches src/luggage_perception/src/lidar_admission_and_filter.cpp:
x/y/z float32, tag uint8 (0 passes the Livox reject mask), timestamp float64
absolute sim ns; header stamp is the window end and stays strictly monotonic;
misses stay inf as scene.scan reports them. /livox/sim_raw_points carries the
organized dense frame on sensor-data QoS; /livox/lidar is the exact
Mid360ScanPatternSampler (cycle_frames=5, seed=360) of that frame on the same
RELIABLE depth-5 QoS the launch-owned node uses. For Newton runs that node
must not also be launched: Lidar owns the sampling. The ROS node is owned by
the caller; Lidar only creates publishers on it. All stamps derive from state
sim_ns, so replay is deterministic.
"""

from __future__ import annotations

from array import array
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from builtin_interfaces.msg import Time
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField

from luggage_sim_runtime.mid360_scan_pattern import Mid360ScanPatternSampler

FRAME_ID = "livox_frame"
RAW_TOPIC = "/livox/sim_raw_points"
LIDAR_TOPIC = "/livox/lidar"
PERIOD_NS = 100_000_000
H_SAMPLES = 720
V_SAMPLES = 128
H_MIN = -math.pi
H_MAX = math.pi
# mid360_origin.xacro: handbook FOV -7..+52 degrees.
V_MIN = -0.12217305
V_MAX = 0.90757121
POINT_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("tag", "u1"),
        ("_pad", "V3"),
        ("timestamp", "<f8"),
    ]
)
FIELDS = (
    ("x", 0, PointField.FLOAT32),
    ("y", 4, PointField.FLOAT32),
    ("z", 8, PointField.FLOAT32),
    ("tag", 12, PointField.UINT8),
    ("timestamp", 16, PointField.FLOAT64),
)
POINT_STEP = POINT_DTYPE.itemsize


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _checked(state):
    _require(isinstance(state, dict), "state must be a dict")
    for name in ("seq", "sim_ns", "epoch"):
        value = state.get(name)
        _require(
            isinstance(value, int) and not isinstance(value, bool) and value > 0,
            f"bad {name}",
        )
    for name, n in (("pose", 7), ("twist", 6), ("q", 6), ("dq", 6)):
        _require(name in state, f"missing {name}")
        values = np.asarray(state[name], dtype="<f8")
        _require(values.shape == (n,) and np.isfinite(values).all(), f"bad {name}")
    fk = state.get("base_fk")
    if fk is not None:
        _require(isinstance(fk, dict) and len(fk) > 0, "bad base_fk")
        for name, matrix in fk.items():
            arr = np.asarray(matrix, dtype="<f8")
            _require(arr.shape == (4, 4) and np.isfinite(arr).all(), f"bad base_fk[{name}]")
    return state


def _slerp(a, b, f):
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    if dot > 1.0 - 1e-9:
        out = a + f * (b - a)
    else:
        theta = math.acos(min(1.0, dot))
        out = math.sin((1.0 - f) * theta) * a + math.sin(f * theta) * b
    return out / np.linalg.norm(out)


def _interp_base_fk(left, right, f):
    _require(isinstance(right, dict) and set(right) == set(left), "base_fk link mismatch")
    names = list(left)
    ml = np.asarray([left[k] for k in names], dtype="<f8")
    mr = np.asarray([right[k] for k in names], dtype="<f8")
    out = ml.copy()
    out[:, :3, 3] = ml[:, :3, 3] + f * (mr[:, :3, 3] - ml[:, :3, 3])
    start = Rotation.from_matrix(ml[:, :3, :3])
    end = Rotation.from_matrix(mr[:, :3, :3])
    delta = (start.inv() * end).as_rotvec()
    out[:, :3, :3] = (start * Rotation.from_rotvec(f * delta)).as_matrix()
    return {name: out[i].tolist() for i, name in enumerate(names)}


def _interp_state(left, right, f, mid_ns):
    out = dict(left)
    out["sim_ns"] = mid_ns
    pl = np.asarray(left["pose"], dtype="<f8")
    pr = np.asarray(right["pose"], dtype="<f8")
    pose = pl.copy()
    pose[:3] = pl[:3] + f * (pr[:3] - pl[:3])
    pose[3:] = _slerp(pl[3:], pr[3:], f)
    out["pose"] = pose.tolist()
    for name in ("twist", "q", "dq"):
        a = np.asarray(left[name], dtype="<f8")
        b = np.asarray(right[name], dtype="<f8")
        out[name] = (a + f * (b - a)).tolist()
    if "base_fk" in left:
        out["base_fk"] = _interp_base_fk(left["base_fk"], right["base_fk"], f)
    return out


def _reliable_qos():
    return QoSProfile(
        depth=5,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
    )


class Lidar:
    """Publishes /livox/sim_raw_points and /livox/lidar from measured steps."""

    def __init__(
        self,
        node,
        scene,
        output,
        *,
        cycle_frames=5,
        seed=360,
        period_ns=PERIOD_NS,
        h_samples=H_SAMPLES,
        v_samples=V_SAMPLES,
        h_min=H_MIN,
        h_max=H_MAX,
        v_min=V_MIN,
        v_max=V_MAX,
        publish_lidar=True,
        ray_timing="midpoint",
        raw_topic=RAW_TOPIC,
        lidar_topic=LIDAR_TOPIC,
    ):
        for name, value in (
            ("cycle_frames", cycle_frames),
            ("h_samples", h_samples),
            ("v_samples", v_samples),
        ):
            _require(
                isinstance(value, int) and not isinstance(value, bool) and value > 0,
                f"bad {name}",
            )
        _require(
            isinstance(seed, int) and not isinstance(seed, bool), "bad seed"
        )
        _require(
            isinstance(period_ns, int) and period_ns > 0 and h_max > h_min and v_max > v_min,
            "bad lidar geometry",
        )
        if ray_timing not in ("midpoint", "per_ray") or (
                ray_timing=="per_ray" and not callable(getattr(scene,"scan_motion",None))):
            raise ValueError("invalid LiDAR timing or scene")
        self._ray_timing = ray_timing
        self._scene = scene
        self._node = node
        self._output = Path(output)
        self._output.mkdir(parents=True, exist_ok=True)
        self._period_ns = period_ns
        n = h_samples * v_samples
        self._n = n
        h = np.linspace(h_min, h_max, h_samples)
        v = np.linspace(v_min, v_max, v_samples)
        grid_v, grid_h = np.meshgrid(v, h, indexing="ij")
        self._precision = ray_timing == "per_ray" and getattr(scene, "precision", False)
        self._dirs = np.stack(
            [
                np.cos(grid_v) * np.cos(grid_h),
                np.cos(grid_v) * np.sin(grid_h),
                np.sin(grid_v),
            ],
            axis=-1,
        ).astype("<f8" if self._precision else "<f4").reshape(-1, 3)
        self._tau = ((np.arange(n) + 0.5) / n) * period_ns
        if self._ray_timing == "per_ray":
            self._tau = np.rint(self._tau).astype(np.int64)
        self._sampler = Mid360ScanPatternSampler(
            cycle_frames=cycle_frames, seed=seed
        )
        self._raw_pub = node.create_publisher(
            PointCloud2, raw_topic, qos_profile_sensor_data
        )
        self._lidar_pub = None
        if publish_lidar:
            self._lidar_pub = node.create_publisher(
                PointCloud2, lidar_topic, _reliable_qos()
            )
        self._frames_file = (self._output / "lidar_frames.jsonl").open("w")
        self._closed = False
        self._epoch = None
        self._prev = None
        self._t0 = None
        self._covered = 0.0
        self._hits = None
        self._stamps = None
        self._frame = None
        self._frame_seq = 0
        self._counts = {
            "states": 0,
            "rejected": 0,
            "skipped_stale": 0,
            "epoch_resets": 0,
            "missed_frames": 0,
            "casts": 0,
            "casts_clamped": 0,
            "frames": 0,
            "raw_bytes": 0,
            "lidar_bytes": 0,
        }

    def stats(self):
        return dict(self._counts)

    def step(self, state):
        if self._closed:
            raise RuntimeError("Lidar is closed")
        try:
            st = _checked(state)
        except ValueError:
            self._counts["rejected"] += 1
            raise
        self._counts["states"] += 1
        if self._epoch is None:
            self._start(st)
            return
        if st["epoch"] != self._epoch:
            if st["sim_ns"] <= self._prev["sim_ns"]:
                self._counts["skipped_stale"] += 1
                return
            self._counts["epoch_resets"] += 1
            self._event("epoch_reset", seq=st["seq"], epoch=st["epoch"])
            self._start(st)
            return
        prev = self._prev
        if st["seq"] <= prev["seq"] or st["sim_ns"] <= prev["sim_ns"]:
            self._counts["skipped_stale"] += 1
            return
        _require(st.get("base_fk", {}).keys() == prev.get("base_fk", {}).keys(), "base_fk link mismatch")
        self._prev = st
        self._advance(prev, st)

    def close(self):
        if self._closed:
            return
        self._closed = True
        summary = dict(self._counts)
        summary.update(
            period_ns=self._period_ns,
            dense_shape=[self._hits.shape[0] if self._hits is not None else 0, 3],
            sampler_frame_index=self._sampler.frame_index,
            layout={
                "point_step": POINT_STEP,
                "fields": [
                    {"name": n, "offset": o, "datatype": d} for n, o, d in FIELDS
                ],
            },
        )
        (self._output / "lidar_summary.json").write_text(
            json.dumps(summary, indent=2, sort_keys=True) + "\n"
        )
        self._frames_file.close()
        if self._lidar_pub is not None:
            self._node.destroy_publisher(self._lidar_pub)
        self._node.destroy_publisher(self._raw_pub)

    def _start(self, st):
        self._epoch = st["epoch"]
        self._prev = st
        self._t0 = -(-st["sim_ns"] // self._period_ns) * self._period_ns
        self._covered = 0.0
        self._hits = np.full((self._n, 3), np.inf, dtype="<f4")
        self._stamps = np.zeros(self._n, dtype="<f8")
        self._frame = {
            "t0_ns": self._t0,
            "cast_calls": 0,
            "casts_clamped": 0,
            "gap_ns": 0,
            "max_step_delta_q": 0.0,
            "max_abs_dq": 0.0,
            "states": 0,
            "q_start": list(st["q"]),
            "q_end": list(st["q"]),
            "n_rays": 0,
            "n_hits": 0,
        }

    def _advance(self, prev, st):
        a, b = prev["sim_ns"], st["sim_ns"]
        t0 = self._t0
        end = t0 + self._period_ns
        if b <= t0:
            return
        nominal_dt = st.get("dt_ns") or (b - a)
        delta_q = float(np.abs(np.asarray(st["q"]) - np.asarray(prev["q"])).max())
        self._frame["max_step_delta_q"] = max(
            self._frame["max_step_delta_q"], delta_q
        )
        self._frame["max_abs_dq"] = max(
            self._frame["max_abs_dq"], float(np.abs(np.asarray(st["dq"])).max())
        )
        self._frame["q_end"] = list(st["q"])
        self._frame["states"] += 1
        if b - a > 1.5 * nominal_dt:
            self._frame["gap_ns"] += b - a
        hi = min(float(b), float(end))
        hi_off = hi - t0
        if hi_off > self._covered:
            mid_off = (self._covered + hi_off) / 2.0
            mid_ns = t0 + mid_off
            mid_ns = min(max(mid_ns, a), b)
            f = (mid_ns - a) / (b - a)
            if f <= 0.0 or f >= 1.0:
                self._counts["casts_clamped"] += 1
                self._frame["casts_clamped"] += 1
            if self._ray_timing == "per_ray":
                # Offsets are monotone. Keep the same half-open acquisition window.
                lo, hi_index = self._tau.searchsorted([self._covered, hi_off])
                sel = slice(lo, hi_index)
            else:
                sel = (self._tau >= self._covered) & (self._tau < hi_off)
            rays = self._dirs[sel]
            if self._ray_timing == "per_ray":
                if (b-a != nominal_dt or prev["seq"]+1 != st["seq"]
                        or prev.get("dt_ns") != nominal_dt):
                    raise ValueError("unbracketed per-ray acquisition")
                stamps = t0 + self._tau[sel]
                points = self._scene.scan_motion([prev, st], rays, (stamps-a)/(b-a))
            else:
                stamps = mid_ns
                points = self._scene.scan(_interp_state(prev, st, f, int(round(mid_ns))), rays)
            pts = np.asarray(points, dtype="<f4")
            if pts.shape != rays.shape:
                raise RuntimeError(
                    f"scene.scan returned {pts.shape}, expected {rays.shape}"
                )
            self._hits[sel] = pts
            self._stamps[sel] = stamps
            self._frame["cast_calls"] += 1
            self._frame["n_rays"] += len(rays) if self._ray_timing == "per_ray" else int(sel.sum())
            self._frame["n_hits"] += int(np.isfinite(pts).all(axis=1).sum())
            self._counts["casts"] += 1
            self._covered = hi_off
        if hi >= end:
            self._emit(st)

    def _emit(self, st):
        t0 = self._t0
        header_ns = t0 + self._period_ns
        buf = np.zeros(self._n, dtype=POINT_DTYPE)
        buf["x"] = self._hits[:, 0]
        buf["y"] = self._hits[:, 1]
        buf["z"] = self._hits[:, 2]
        buf["timestamp"] = self._stamps
        data = buf.tobytes()
        raw = self._cloud(data, header_ns, self._n // V_SAMPLES, V_SAMPLES)
        self._raw_pub.publish(raw)
        self._counts["raw_bytes"] += len(data)
        stratum_width = 0
        if self._lidar_pub is not None:
            sampled, stratum_width, reason = self._sampler.sample_frame(
                self._n // V_SAMPLES,
                V_SAMPLES,
                POINT_STEP,
                (self._n // V_SAMPLES) * POINT_STEP,
                data,
            )
            if reason is not None:
                raise RuntimeError(f"scan pattern sampler rejected frame: {reason}")
            lidar = self._cloud(
                bytes(sampled), header_ns, stratum_width, 1
            )
            self._lidar_pub.publish(lidar)
            self._counts["lidar_bytes"] += len(sampled)
        finite = np.isfinite(self._hits).all(axis=1)
        record = {
            "kind": "frame",
            "frame_seq": self._frame_seq,
            "epoch": self._epoch,
            "t0_ns": t0,
            "header_ns": header_ns,
            "stamp_min_ns": float(self._stamps[finite].min()) if finite.any() else None,
            "stamp_max_ns": float(self._stamps[finite].max()) if finite.any() else None,
            "n_dense": self._n,
            "n_hits": int(finite.sum()),
            "n_inf": int((~finite).sum()),
            "stratum_width": stratum_width,
            "sampler_frame_index": self._sampler.frame_index,
            "motion": {
                "moved": self._frame["max_step_delta_q"] > 1e-6,
                "max_step_delta_q": self._frame["max_step_delta_q"],
                "max_abs_dq": self._frame["max_abs_dq"],
                "states": self._frame["states"],
                "gap_ns": self._frame["gap_ns"],
                "casts_clamped": self._frame["casts_clamped"],
                "q_start": self._frame["q_start"],
                "q_end": self._frame["q_end"],
            },
        }
        if self._ray_timing == "per_ray":
            record["ray_timing"] = self._ray_timing
            if self._precision:
                record["geometry_precision"] = "double"
            if self._lidar_pub is not None:
                record["wire_sha256"] = hashlib.sha256(sampled).hexdigest()
        self._frames_file.write(json.dumps(record) + "\n")
        if self._frame["gap_ns"]:
            self._event("frame_gap", frame_seq=self._frame_seq, gap_ns=self._frame["gap_ns"])
        self._counts["frames"] += 1
        self._frame_seq += 1
        self._t0 = header_ns
        boundary = (st["sim_ns"] // self._period_ns) * self._period_ns
        skipped = (boundary - self._t0) // self._period_ns
        if skipped > 0:
            self._counts["missed_frames"] += int(skipped)
            self._event("frames_skipped", n=int(skipped), resume_ns=boundary)
            self._t0 = boundary
        self._covered = 0.0
        self._hits = np.full((self._n, 3), np.inf, dtype="<f4")
        self._stamps = np.zeros(self._n, dtype="<f8")
        self._frame = {
            "t0_ns": self._t0,
            "cast_calls": 0,
            "casts_clamped": 0,
            "gap_ns": 0,
            "max_step_delta_q": 0.0,
            "max_abs_dq": 0.0,
            "states": 0,
            "q_start": list(st["q"]),
            "q_end": list(st["q"]),
            "n_rays": 0,
            "n_hits": 0,
        }

    def _cloud(self, data, header_ns, width, height):
        msg = PointCloud2()
        msg.header.frame_id = FRAME_ID
        msg.header.stamp = Time(
            sec=header_ns // 1_000_000_000, nanosec=header_ns % 1_000_000_000
        )
        msg.height = height
        msg.width = width
        msg.fields = [
            PointField(name=name, offset=offset, datatype=datatype, count=1)
            for name, offset, datatype in FIELDS
        ]
        msg.is_bigendian = False
        msg.point_step = POINT_STEP
        msg.row_step = width * POINT_STEP
        msg.is_dense = False
        # A typed byte array avoids two Python validation passes over every byte.
        msg.data = array("B", data)
        return msg

    def _event(self, kind, **fields):
        record = {"kind": "event", "event": kind, "sim_ns": self._prev["sim_ns"]}
        record.update(fields)
        if self._ray_timing == "per_ray":
            record["ray_timing"] = self._ray_timing
            if self._precision:
                record["geometry_precision"] = "double"
        self._frames_file.write(json.dumps(record) + "\n")


def replay_scan(scene, states, offset_ns, directions):
    """One bracketed 100 ms scan. The live midpoint publisher stays unchanged."""
    from luggage_sim_runtime.mid360_scan_pattern import measured_schedule

    offsets, rays = measured_schedule(offset_ns, directions)
    times = np.array([s["sim_ns"] for s in states], dtype=np.int64)
    if (len(times) < 2 or times[-1] - times[0] != PERIOD_NS
            or len({s["epoch"] for s in states}) != 1
            or len({s["dt_ns"] for s in states}) != 1
            or states[0]["dt_ns"] not in (5_000_000, 10_000_000)
            or not np.all(np.diff(times) == states[0]["dt_ns"])):
        raise ValueError("broken LiDAR state history")
    stamps = times[0] + offsets
    return stamps, scene.scan_motion(states, rays, offsets / states[0]["dt_ns"])
