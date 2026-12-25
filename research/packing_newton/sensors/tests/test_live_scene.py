"""PR10+11 actual-mesh renderer against the real PR09c cycle10 evidence."""
import json
import os
from pathlib import Path

import numpy as np
import pytest

try:
    from packing_newton.sensors import live_mesh, live_scene
except ModuleNotFoundError as error:
    if error.name != "packing_newton":
        raise
    from research.packing_newton.sensors import live_mesh, live_scene

ASSETS = os.environ.get("NEWTON_TEST_ASSETS")
RUN = Path(os.environ.get(
    "NEWTON_TEST_CYCLE_RUN",
    "/home/adamliao/work/elfin_humble_ws/docs/status/evidence/newton-migration/"
    "09c/4a10856df992c11e07c088c2c409af4c974d5cfa/r01/cycle10"))

pytestmark = pytest.mark.skipif(
    ASSETS is None or not (Path(ASSETS) / "manifest.json").is_file(),
    reason="set NEWTON_TEST_ASSETS to an exported Newton asset package")


def state_near(scene, fraction):
    """A parsed steps.jsonl row near a file fraction, without a full parse."""
    path = scene.run / "steps.jsonl"
    with path.open("rb") as stream:
        stream.seek(int(fraction * path.stat().st_size))
        stream.readline()
        for _ in range(10):
            row = json.loads(stream.readline())
            if row.get("kind") == "state" and "base_fk" in row:
                return row
    raise AssertionError("no state row near the requested fraction")


@pytest.fixture(scope="module")
def scene():
    return live_scene.LiveScene(ASSETS, run=RUN)


@pytest.fixture(scope="module")
def states(scene):
    first = scene.states({1})[1]
    return first, state_near(scene, 0.5)


def test_camera_contract(scene, states):
    rgb, depth, k = scene.camera(states[0])
    assert rgb.shape == (scene.height, scene.width, 3) and rgb.dtype == np.uint8
    assert depth.shape == (scene.height, scene.width) and depth.dtype == np.float32
    assert k.shape == (3, 3)
    assert k[0, 0] == pytest.approx(scene.intrinsics["fx"])
    assert k[1, 1] == pytest.approx(scene.intrinsics["fy"])
    assert k[0, 2] == pytest.approx(scene.intrinsics["cx"])
    assert k[1, 2] == pytest.approx(scene.intrinsics["cy"])
    assert not np.isnan(depth).any()
    finite = np.isfinite(depth)
    assert 0.0 < finite.mean() < 1.0
    assert depth[finite].min() >= scene.near
    assert depth[finite].max() <= scene.far


def test_camera_first_return_lands_on_the_carryon(scene, states):
    first = states[0]
    rgb, depth, k = scene.camera(first)
    pose = scene.container @ _pose(first["pose"])
    camera = scene.base @ np.asarray(first["base_fk"]["camera_depth_optical_frame"])
    camera_space = camera[:3, :3].T @ (pose[:3, 3] - camera[:3, 3])
    assert camera_space[2] > scene.near
    fx, fy = scene.intrinsics["fx"], scene.intrinsics["fy"]
    cx, cy = scene.intrinsics["cx"], scene.intrinsics["cy"]
    column = int(round(fx * camera_space[0] / camera_space[2] + cx))
    row = int(round(fy * camera_space[1] / camera_space[2] + cy))
    assert 0 <= row < scene.height and 0 <= column < scene.width
    pixel = depth[row, column]
    assert np.isfinite(pixel)
    # The ray hits the box surface in front of its centre, never behind it.
    assert scene.near <= pixel < camera_space[2] + 0.05
    # The textured carryon, not a flat palette patch, fills much of the view.
    assert len(np.unique(rgb.reshape(-1, 3), axis=0)) > 20


def test_camera_moves_with_the_state(scene, states):
    depth_a = scene.camera(states[0])[1]
    depth_b = scene.camera(states[1])[1]
    assert not np.array_equal(depth_a, depth_b)


def test_camera_is_deterministic_without_scene_rebuild(scene, states):
    first = scene.camera(states[0])
    again = scene.camera(states[0])
    assert np.array_equal(first[0], again[0])
    assert np.array_equal(first[1], again[1])


def test_scan_contract_and_first_return(scene, states):
    azimuth = np.linspace(-np.pi, np.pi, 96)
    elevation = np.linspace(-0.12217305, 0.90757121, 32)
    az, el = np.meshgrid(azimuth, elevation)
    rays = np.stack([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el),
                     np.sin(el)], axis=2).reshape(-1, 3)
    points = scene.scan(states[0], rays)
    assert points.shape == (len(rays), 3) and points.dtype == np.float32
    near, far = scene.scan_range
    norms = np.linalg.norm(points, axis=1)
    finite = np.isfinite(points[:, 0])
    assert finite.any()
    assert scene.range_resolution == .01
    bins = norms[finite].astype(float) / scene.range_resolution
    np.testing.assert_allclose(bins, np.rint(bins), rtol=0, atol=5e-4)
    assert norms[finite].min() >= near
    assert norms[finite].max() <= far
    assert (points[~finite] == np.inf).all()
    # Livox-local returns reproject into the recorded livox_frame pose.
    pose = scene.base @ np.asarray(states[0]["base_fk"]["livox_frame"])
    world = points[finite].astype(float) @ pose[:3, :3].T + pose[:3, 3]
    assert world[:, 2].min() > -0.5
    assert world[:, 2].max() < 2.3


def test_scan_rejects_degenerate_rays(scene, states):
    with pytest.raises(ValueError):
        scene.scan(states[0], np.array([[np.nan, 0.0, 1.0]]))
    with pytest.raises(ValueError):
        scene.scan(states[0], np.zeros((1, 3)))


def test_camera_rejects_states_without_link_poses(scene):
    state = {"pose": [0.0] * 7, "base_fk": {}}
    with pytest.raises(ValueError):
        scene.camera(state)


def _pose(values):
    pose = live_mesh.quat_matrix(values[3:])
    pose[:3, 3] = values[:3]
    return pose


def test_texture_pixels_follow_the_frozen_chart_mapping():
    texture = np.array([[[10, 0, 0], [20, 0, 0]], [[30, 0, 0], [40, 0, 0]]], dtype=np.uint8)
    mapping = {
        "face": np.array([0, 3]),
        "source": np.array([7, 9]),
        "weights": np.array([np.eye(3), np.eye(3)]),
        "uv": np.array([[[0.0, 0.0], [0.5, 0.0], [0.0, 0.5]],
                        [[0.0, 0.0], [0.5, 0.0], [0.0, 0.5]]]),
        "texture": texture,
    }
    ids = np.array([0, 0])
    uvs = np.array([[0.2, 0.2], [0.1, 0.1]])
    rgb = live_scene.texture_pixels(ids, uvs, mapping)
    first_uv = [0.1, 0.1]
    second_uv = [0.05, 0.05]
    h, w = texture.shape[:2]
    x, y = np.floor(np.array([first_uv, second_uv]) * [w, h]).astype(int).T
    expected = texture[(-1 - y) % h, x % w]
    assert np.array_equal(rgb, expected)


def test_select_chart_prefers_the_best_contained_chart():
    mapping = {
        "face": np.array([0, 0, 1]),
        "weights": np.array([[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                             [[0.2, 0.4, 0.4], [0.2, 0.4, 0.4], [0.2, 0.4, 0.4]],
                             np.eye(3)]),
    }
    chosen = live_scene.select_chart(np.array([0, 0, 1]), np.eye(3), mapping)
    assert chosen.tolist() == [1, 1, 2]


def test_proof_frames_saved(scene, states, tmp_path):
    rgb, depth, _ = scene.camera(states[0])
    Image = pytest.importorskip("PIL.Image")
    Image.fromarray(rgb).save(tmp_path / "n04-camera.png")
    grey = np.zeros_like(depth, dtype=np.uint8)
    visible = np.isfinite(depth)
    grey[visible] = np.clip(255.0 * depth[visible] / scene.far, 0, 255)
    Image.fromarray(grey).save(tmp_path / "n04-depth.png")
    rays = np.array([[0.0, 0.0, -1.0], [0.0, 0.0, 1.0]])
    scene.scan(states[0], rays)
    assert (tmp_path / "n04-camera.png").stat().st_size > 0


def test_parked_instance_cannot_win_even_at_short_range(monkeypatch):
    from types import SimpleNamespace
    test = object.__new__(live_scene.LiveScene)
    test._carryon_parts = [0, 1]
    test._parts = [SimpleNamespace(pose=None, scene=t) for t in (3., 1.)]
    monkeypatch.setattr(live_scene, "_cast", lambda scene, *_: {
        't_hit': SimpleNamespace(numpy=lambda: np.asarray([scene]))})

    def nearest(generation):
        state = dict(arrival=dict(generation=generation), bodies=[[], []])
        return test._cast_all(state, np.zeros(3), np.array([[1., 0., 0.]]), 0., 10.)[0][0]

    assert nearest(1) == 3.
    assert nearest(3) == 1.
    with pytest.raises(ValueError, match="invalid staged"):
        nearest(2)
