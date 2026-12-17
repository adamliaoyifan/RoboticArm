"""Behavioral controls for the G10 relative fit. Test geometry never enters the estimator."""

import json
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_perception.eval.eof_fit import (
    Correction,
    solve,
    plane,
    paired_leg,
    align_planes,
    horizontal,
    verdict,
    IDENTITY,
)

LABELS = json.loads(Path(__file__).with_name("g10_regions.json").read_text())


def scene(rng):
    floor = rng.uniform([-2.9, -2, 0], [-0.4, -0.45, 0], (18000, 3))
    box = rng.uniform([-2, -1.425, 0.21], [-1.5, -1.075, 0.21], (5000, 3))
    rods = [
        rng.uniform([x - 0.01, -0.975, 0.11], [x + 0.01, -0.955, 0.35], (1200, 3))
        for x in (-0.79, -0.5)
    ]
    return np.vstack([floor, box, *rods])


def observations(rng, truth):
    xyz = scene(rng)
    K = np.array(LABELS["K"]).reshape(3, 3)
    samples = {}
    for i, matrix in LABELS["synthetic_views"].items():
        T = np.array(matrix)
        optical = (xyz - T[:3, 3]) @ T[:3, :3]
        uv = optical @ K.T
        visible = ((uv[:, :2] / uv[:, 2:] >= 0) & (uv[:, :2] / uv[:, 2:] < [640, 360])).all(axis=1)

        def measure(points):
            seen = points[visible & (rng.random(len(points)) >= 0.1)]
            return seen + rng.normal(0, 0.002, seen.shape)

        camera = measure((optical - truth.translation) @ truth.rotation / truth.gain)
        samples[int(i)] = dict(
            xyz=camera, index=np.zeros(len(camera), int), poses=T[None], lidar=measure(xyz)
        )
    return samples


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("case", ["identity", "translation", "rotation", "gain", "combined"])
def test_matrix(seed, case):
    rng = np.random.default_rng(seed)
    R = (
        Rotation.from_rotvec([2, -1, 0.5], degrees=True).as_matrix()
        if case in ("rotation", "combined")
        else np.eye(3)
    )
    t = np.array([0.01, -0.015, 0.02]) if case in ("translation", "combined") else np.zeros(3)
    gain = 0.98 if case in ("gain", "combined") else 1.0
    samples = observations(rng, Correction(R, t, gain))
    if case == "combined":
        # Independent one-metre gauge observed in camera coordinates, no estimator access to extrinsics.
        endpoints = rng.normal(0, 0.002, (2, 200, 3))
        endpoints[1, :, 0] += 1 / gain
        measured = 1 / np.linalg.norm(np.diff(endpoints.mean(axis=1), axis=0))
        for data in samples.values():
            data["xyz"] *= measured
    models, _ = solve(samples, LABELS)
    result = models["scale_full" if case == "gain" else "rigid_full"]
    assert np.linalg.norm(result.translation - t) <= 0.005
    assert np.rad2deg(Rotation.from_matrix(R.T @ result.rotation).magnitude()) <= 0.3
    assert abs((measured if case == "combined" else result.gain) - gain) <= 0.005


def test_missing_and_collinear():
    with pytest.raises(ValueError):
        plane(np.empty((0, 3)))
    with pytest.raises(ValueError):
        plane(np.ones((20, 3)))
    with pytest.raises(ValueError):
        horizontal(IDENTITY, np.array([0.0, 0.0, 1.0]), [])
    with pytest.raises(ValueError):
        horizontal(IDENTITY, np.array([0.0, 0.0, 1.0]), [(np.zeros(3), np.zeros(3), np.eye(4))] * 3)
    data = observations(np.random.default_rng(0), IDENTITY)
    for window in data.values():
        window["lidar"] = window["lidar"][window["lidar"][:, 2] < 0.08]
    with pytest.raises(ValueError, match="missing"):
        solve(data, LABELS)


def test_no_gauge_cannot_identify_both():
    n = np.array([0.0, 0.0, 1.0])
    a, b = align_planes((n, 1.0), (n, 0.98))
    assert a.gain == 1.0 and np.allclose(b.translation, 0)
    assert np.isclose(a.translation[2] + a.gain, b.gain)


def test_leg_requires_shared_sections():
    a = np.repeat([[0.0, 0.0, h] for h in [1, 3, 5, 7]], 3, axis=0)
    assert paired_leg(a, a + [0, 0, 2], [[-1, -1, 0], [1, 1, 10]])[0] is None


def test_gate_missing_cells_and_failed_limits():
    rows = {}
    for i in LABELS["pickup"] + LABELS["transfer"]:
        rows[i] = {}
        for k, err in [("raw", 40), ("candidate", 3)]:
            rows[i][k] = dict(
                leg=err,
                center=err,
                **{
                    s: dict(n=100, paired=100, median=err, p95=err)
                    for s in ("floor", "case", "uld", "red")
                },
            )
    assert verdict(rows, LABELS, "candidate")["status"] == "passed"
    for i in LABELS["pickup"]:
        rows[i]["candidate"]["leg"] = 13
    assert verdict(rows, LABELS, "candidate")["status"] == "failed"
    rows[457]["candidate"]["red"] = {"n": 98, "paired": 110}
    assert verdict(rows, LABELS, "candidate")["status"] == "not_evaluated"


def test_preview_roundtrip_on_known_offset(tmp_path):
    """End-to-end positive control. Use an independent synthetic source identity."""
    from luggage_description.sensor_extrinsics import recorded_profile, load_profile
    from luggage_perception.eval.eof_fit import evaluate

    xml = (
        "<robot>"
        + "".join(
            f'<joint type="fixed"><parent link="elfin_end_link"/><child link="{frame}"/></joint>'
            for frame in ["camera_link", "livox_frame"]
        )
        + "</robot>"
    )
    base = recorded_profile(xml, np.eye(4), "a" * 64, np.eye(3))
    labels = dict(LABELS, profile=base.profile_sha256)
    (tmp_path / "split.json").write_text(json.dumps(labels))
    rng = np.random.default_rng(10)
    T = np.eye(4)
    T[:3, 3] = [-1.6, -1.2, 1.5]
    for i in [labels["floor"], *labels["features"], *labels["pickup"], *labels["transfer"]]:
        p = scene(rng)[::3]
        if i in labels["transfer"]:
            p = np.vstack(
                [rng.uniform([-0.5, -0.5, h], [0.5, 0.5, h], (5000, 3)) for h in [0.53, 1.29]]
            )
        np.savez(
            tmp_path / f"input{i}.npz",
            xyz=p - T[:3, 3] - [0, 0, 0.02],
            poses=T[None],
            index=np.zeros(len(p), int),
            lidar=p,
        )
    evaluate(tmp_path, base)
    result = load_profile(tmp_path / "coarse_preview.yaml", source_sha256=base.source_sha256)
    assert result.gain == 1.0
    assert result.transform("camera")[:3, 3] == pytest.approx([0, 0, 0.02], abs=0.0001)
