"""Behavior tests for luggage_newton.lidar (PR11).

The fake node captures PointCloud2 publishes without DDS; the fake scene is a
plane at z = 1 + q[0], so every hit's z equals the plane height at the cast
time and motion consistency is asserted per point against the joint ramp.
"""

import json
import os
from pathlib import Path

import numpy as np
import pytest
from rclpy.qos import ReliabilityPolicy, qos_profile_sensor_data

from luggage_sim_runtime.mid360_scan_pattern import Mid360ScanPatternSampler
from luggage_newton import lidar as lidar_mod
from luggage_newton.lidar import (
    LIDAR_TOPIC,
    PERIOD_NS,
    POINT_DTYPE,
    RAW_TOPIC,
    Lidar,
)

STEPS = Path(os.environ.get(
    "NEWTON_TEST_CYCLE_STEPS",
    "/home/adamliao/work/elfin_humble_ws/docs/status/evidence/newton-migration/"
    "09c/4a10856df992c11e07c088c2c409af4c974d5cfa/r01/cycle10/steps.jsonl"
))


class _Pub:
    def __init__(self, log, topic):
        self._log = log
        self.topic = topic

    def publish(self, msg):
        self._log.append((self.topic, msg))


class _Node:
    def __init__(self):
        self.log = []
        self.pubs = []

    def create_publisher(self, mtype, topic, qos):
        self.pubs.append((topic, mtype, qos))
        return _Pub(self.log, topic)

    def destroy_publisher(self, pub):
        self.pubs = [p for p in self.pubs if p[0] != pub.topic]


class _PlaneScene:
    """Rays with dz>1e-6 hit a plane at z = height(state); others miss."""

    def __init__(self, height=None, observe=None):
        self.height = height or (lambda state: 1.0)
        self.observe = observe
        self.calls = []

    def scan(self, state, rays):
        assert isinstance(rays, np.ndarray)
        assert rays.dtype == np.float32
        assert rays.ndim == 2 and rays.shape[1] == 3
        assert rays.flags.c_contiguous
        self.calls.append((int(state["sim_ns"]), np.asarray(state["q"], float)))
        if self.observe is not None:
            self.observe(state)
        out = np.full((len(rays), 3), np.inf, dtype="<f4")
        h = float(self.height(state))
        hit = rays[:, 2] > 1e-6
        out[hit] = rays[hit] * (h / rays[hit, 2])[:, None]
        return out


def make_state(seq, sim_ns, q0=0.0, epoch=1, dt_ns=10_000_000, base_fk=None):
    state = dict(
        schema=1,
        world="carryon-A",
        epoch=epoch,
        dt_ns=dt_ns,
        kind="state",
        seq=seq,
        sim_ns=sim_ns,
        contacts=0,
        pose=[0.0, 0.0, 0.9, 0.0, 0.0, 0.0, 1.0],
        twist=[0.0] * 6,
        q=[q0] * 6,
        dq=[0.0] * 6,
    )
    if base_fk is not None:
        state["base_fk"] = base_fk
    return state


def rz_transform(angle, tx):
    c, s = np.cos(angle), np.sin(angle)
    return [
        [c, -s, 0.0, tx],
        [s, c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def rz_angle(matrix):
    m = np.asarray(matrix)
    return float(np.arctan2(m[1, 0], m[0, 0]))


def run_steps(lid, n, dt_ns=10_000_000, start_ns=10_000_000, ramp=0.0, epoch=1):
    for i in range(n):
        sim = start_ns + i * dt_ns
        q0 = ramp * i / max(1, n - 1)
        lid.step(make_state(i + 1, sim, q0=q0, dt_ns=dt_ns, epoch=epoch))


def raw_frames(node):
    return [m for t, m in node.log if t == RAW_TOPIC]


def lidar_frames(node):
    return [m for t, m in node.log if t == LIDAR_TOPIC]


def points(msg):
    return np.frombuffer(msg.data, dtype=POINT_DTYPE)


def expected_q(sim_ns, start_ns, n, dt_ns, ramp):
    return ramp * (sim_ns - start_ns) / ((n - 1) * dt_ns)


def expected_dirs(v_samples=128, h_samples=720):
    v = np.linspace(lidar_mod.V_MIN, lidar_mod.V_MAX, v_samples)
    h = np.linspace(lidar_mod.H_MIN, lidar_mod.H_MAX, h_samples)
    gv, gh = np.meshgrid(v, h, indexing="ij")
    return np.stack(
        [np.cos(gv) * np.cos(gh), np.cos(gv) * np.sin(gh), np.sin(gv)], axis=-1
    ).astype("<f4")


def test_layout_rate_and_monotonic_headers(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    run_steps(lid, 300)
    lid.close()
    raw = raw_frames(node)
    assert len(raw) == 29
    stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in raw]
    assert stamps == [PERIOD_NS * k for k in range(2, 31)]
    for m in raw:
        assert m.header.frame_id == "livox_frame"
        assert (m.width, m.height) == (720, 128)
        assert m.point_step == 24 and m.row_step == 720 * 24
        assert m.is_bigendian is False and m.is_dense is False
        assert len(m.data) == 720 * 128 * 24
        assert [(f.name, f.offset, f.datatype, f.count) for f in m.fields] == [
            ("x", 0, 7, 1),
            ("y", 4, 7, 1),
            ("z", 8, 7, 1),
            ("tag", 12, 2, 1),
            ("timestamp", 16, 8, 1),
        ]


def test_lidar_stream_is_exact_sampler_of_dense(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    run_steps(lid, 300)
    lid.close()
    raw, out = raw_frames(node), lidar_frames(node)
    assert len(out) == len(raw) == 29
    ref = Mid360ScanPatternSampler(cycle_frames=5, seed=360)
    for dense, published in zip(raw, out):
        sampled, width, reason = ref.sample_frame(
            720, 128, 24, 720 * 24, dense.data
        )
        assert reason is None
        assert bytes(published.data) == sampled
        assert (published.width, published.height) == (width, 1)
        assert published.row_step == width * 24
        assert published.point_step == 24
        assert published.header.stamp == dense.header.stamp
        assert [f.name for f in published.fields] == [f.name for f in dense.fields]


def test_motion_consistent_per_point_and_bucketed_stamps(tmp_path):
    ramp, start, n, dt = 0.09, 10_000_000, 300, 10_000_000
    node = _Node()
    scene = _PlaneScene(height=lambda s: 1.0 + s["q"][0])
    lid = Lidar(node, scene, tmp_path)
    run_steps(lid, n, start_ns=start, ramp=ramp)
    lid.close()
    assert len(raw_frames(node)) == 29
    for dense in raw_frames(node):
        pts = points(dense)
        header = dense.header.stamp.sec * 10**9 + dense.header.stamp.nanosec
        finite = np.isfinite(pts["z"])
        assert finite.sum() == 80640 and (~finite).sum() == 11520
        ts = pts["timestamp"][finite]
        assert ts.min() >= header - PERIOD_NS and ts.max() < header
        assert len(np.unique(pts["timestamp"])) == 10
        assert len(np.unique(ts)) == 9
        q = expected_q(ts, start, n, dt, ramp)
        assert np.abs(pts["z"][finite] - (1.0 + q)).max() < 1e-5
        assert (pts["tag"] == 0).all()
    assert len(scene.calls) == 290
    mids = [c[0] for c in scene.calls]
    assert mids == sorted(mids)
    assert lid.stats()["casts"] == 290 and lid.stats()["casts_clamped"] == 0


def test_misses_follow_fov_grid(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    run_steps(lid, 30)
    lid.close()
    dirs = expected_dirs()
    inf_rows = (dirs[..., 2] <= 1e-6).sum()
    dense = points(raw_frames(node)[0])
    assert (~np.isfinite(dense["z"])).sum() == int(inf_rows)
    hit = np.isfinite(dense["z"])
    assert np.isfinite(dense["timestamp"][hit]).all()


def test_five_ms_stream_has_twenty_buckets(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    # 399 states: last sim lands exactly on a window boundary, so no trailing
    # interval casts into a window that is never emitted.
    run_steps(lid, 399, dt_ns=5_000_000)
    lid.close()
    assert len(raw_frames(node)) == 19
    for dense in raw_frames(node):
        ts = points(dense)["timestamp"]
        assert len(np.unique(ts)) == 20
    assert len(scene.calls) == 19 * 20
    assert lid.stats()["casts"] == 380


def test_gap_skips_frames_keeps_headers_monotonic(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    for i in range(1, 101):
        lid.step(make_state(i, i * 10_000_000))
    jump_seq, jump_sim = 101, (101 * 10_000_000) + 250_000_000
    lid.step(make_state(jump_seq, jump_sim))
    for i in range(102, 152):
        lid.step(make_state(i, jump_sim + (i - 101) * 10_000_000))
    lid.close()
    stamps = [
        m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in raw_frames(node)
    ]
    assert stamps == sorted(stamps)
    assert lid.stats()["missed_frames"] == 1
    assert lid.stats()["casts_clamped"] == 1
    assert lid.stats()["frames"] == len(stamps) == 15
    lines = [json.loads(x) for x in (tmp_path / "lidar_frames.jsonl").read_text().splitlines()]
    assert any(e.get("event") == "frames_skipped" for e in lines)


def test_epoch_reset_and_late_old_epoch_state(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    run_steps(lid, 50, epoch=1)
    lid.step(make_state(51, 510_000_000, epoch=2))
    for i in range(52, 82):
        lid.step(make_state(i, 510_000_000 + (i - 51) * 10_000_000, epoch=2))
    lid.step(make_state(53, 10_000_000, epoch=1))
    lid.close()
    assert lid.stats()["epoch_resets"] == 1
    assert lid.stats()["skipped_stale"] == 1
    lines = [json.loads(x) for x in (tmp_path / "lidar_frames.jsonl").read_text().splitlines()]
    epochs = {e["epoch"] for e in lines if e.get("kind") == "frame"}
    assert epochs == {1, 2}


def test_invalid_states_raise_and_are_counted(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    with pytest.raises(ValueError):
        lid.step(make_state(1, 10_000_000) | {"pose": [0.0] * 6})
    assert lid.stats()["rejected"] == 1
    with pytest.raises(ValueError):
        lid.step(make_state(1, 10_000_000) | {"q": [0.0] * 5})
    with pytest.raises(ValueError):
        lid.step("state")
    lid.step(make_state(1, 10_000_000))
    lid.step(make_state(1, 20_000_000))
    # Fresh seq with an earlier sim is accepted: prev is only the last
    # accepted state, so sim_ns stays monotonic across the accepted stream.
    lid.step(make_state(2, 15_000_000))
    assert lid.stats()["skipped_stale"] == 1
    assert lid.stats()["states"] == 3
    lid.close()


def test_close_summary_topics_qos(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    run_steps(lid, 120)
    topics = {t: q for t, _, q in node.pubs}
    assert set(topics) == {RAW_TOPIC, LIDAR_TOPIC}
    assert topics[RAW_TOPIC].reliability == ReliabilityPolicy.BEST_EFFORT
    assert topics[RAW_TOPIC].reliability == qos_profile_sensor_data.reliability
    assert topics[LIDAR_TOPIC].reliability == ReliabilityPolicy.RELIABLE
    assert topics[LIDAR_TOPIC].depth == 5
    lid.close()
    summary = json.loads((tmp_path / "lidar_summary.json").read_text())
    assert summary["frames"] == 11
    assert summary["casts"] == 110
    assert summary["layout"]["point_step"] == 24
    lines = (tmp_path / "lidar_frames.jsonl").read_text().splitlines()
    assert len([x for x in lines if json.loads(x)["kind"] == "frame"]) == 11
    lid.close()
    with pytest.raises(RuntimeError):
        lid.step(make_state(200, 2_000_000_000))


def test_lidar_publish_optional(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path, publish_lidar=False)
    run_steps(lid, 120)
    assert [t for t, _, _ in node.pubs] == [RAW_TOPIC]
    assert lidar_frames(node) == []
    assert len(raw_frames(node)) == 11
    lid.close()


def test_deterministic_replay_bytes(tmp_path):
    for name in ("a", "b"):
        node, scene = _Node(), _PlaneScene()
        lid = Lidar(node, scene, tmp_path / name)
        run_steps(lid, 30)
        lid.close()
        globals()[f"data_{name}"] = bytes(raw_frames(node)[0].data)
    assert data_a == data_b


def test_base_fk_interpolated_at_midpoint(tmp_path):
    start, n, dt = 100_000_000, 191, 10_000_000
    seen = []
    scene = _PlaneScene(observe=lambda s: seen.append((int(s["sim_ns"]), s["base_fk"])))
    lid = Lidar(_Node(), scene, tmp_path)
    for i in range(n):
        sim = start + i * dt
        frac_i = i / (n - 1)
        lid.step(make_state(
            i + 1, sim,
            base_fk={
                "link_a": rz_transform(0.2 * frac_i, 0.1 * frac_i),
                "link_b": rz_transform(0.4 * frac_i, 0.0),
            },
        ))
    lid.close()
    assert len(seen) == 19 * 10
    prev_ns = 0
    for mid_ns, fk in seen:
        assert mid_ns > prev_ns
        prev_ns = mid_ns
        frac = (mid_ns - start) / ((n - 1) * dt)
        assert rz_angle(fk["link_a"]) == pytest.approx(0.2 * frac, abs=1e-9)
        assert rz_angle(fk["link_b"]) == pytest.approx(0.4 * frac, abs=1e-9)
        assert fk["link_a"][0][3] == pytest.approx(0.1 * frac, abs=1e-9)
        assert set(fk) == {"link_a", "link_b"}


def test_base_fk_link_mismatch_rejects(tmp_path):
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    lid.step(make_state(1, 105_000_000, base_fk={"a": rz_transform(0.0, 0.0)}))
    with pytest.raises(ValueError, match="base_fk"):
        lid.step(make_state(
            2, 115_000_000,
            base_fk={"a": rz_transform(0.1, 0.0), "b": rz_transform(0.0, 0.0)},
        ))
    lid.close()
    assert lid.stats()["states"] == 2


def test_replay_pr09c_real_steps(tmp_path):
    if not STEPS.exists():
        pytest.skip("PR09c evidence not mounted")
    node, scene = _Node(), _PlaneScene()
    lid = Lidar(node, scene, tmp_path)
    n_states = 0
    frames_seen = 0
    prev_stamp = 0
    stamp_diffs = set()
    moved = False
    prev_q = None

    def check_frame(msg):
        nonlocal frames_seen, prev_stamp
        pts = points(msg)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        assert stamp > prev_stamp
        stamp_diffs.add(stamp - prev_stamp if prev_stamp else 0)
        prev_stamp = stamp
        finite = np.isfinite(pts["z"])
        assert finite.sum() == 80640
        assert len(np.unique(pts["timestamp"][finite])) <= 10
        frames_seen += 1

    with STEPS.open() as fh:
        for line in fh:
            st = json.loads(line)
            n_states += 1
            lid.step(st)
            q = np.asarray(st["q"], float)
            if prev_q is not None and np.abs(q - prev_q).max() > 1e-6:
                moved = True
            prev_q = q
            # Drain online: never retain dense frames (each is ~2.2 MB).
            while node.log:
                topic, msg = node.log.pop(0)
                if topic == RAW_TOPIC:
                    check_frame(msg)
    lid.close()

    assert frames_seen >= 1000
    assert lid.stats()["frames"] == frames_seen
    assert lid.stats()["skipped_stale"] == 0
    frame_lines = 0
    with (tmp_path / "lidar_frames.jsonl").open() as fh:
        for line in fh:
            if json.loads(line).get("kind") == "frame":
                frame_lines += 1
    assert frame_lines == frames_seen
    summary = json.loads((tmp_path / "lidar_summary.json").read_text())
    assert summary["states"] == n_states
    assert moved
    if summary["missed_frames"] == 0 and summary["casts_clamped"] == 0:
        assert stamp_diffs == {0, PERIOD_NS}
