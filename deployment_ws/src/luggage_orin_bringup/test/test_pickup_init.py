"""G10 trial projection, measured support and evidence are a single session."""
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_description.sensor_extrinsics import CAMERA, load_preview
from luggage_perception.pickup_preview import PickupPreview
from luggage_perception.platform_free_pipeline import PlatformFreeDetector
from luggage_perception.semantic_segmenter import LABEL_CARGO, LABEL_ROBOT_ARM
from luggage_perception.top_support_estimator import TopSurfaceEstimate

CONFIG = Path(__file__).resolve().parents[3]/'config/g10_camera_preview.yaml'
DIGEST = json.loads(CONFIG.read_text())['profile_sha256']


def test_profile_rejects_substitution_and_wrong_camera(tmp_path):
    doc = json.loads(CONFIG.read_text())
    doc['depth_model']['gain'] = 1
    invalid = tmp_path/'changed.yaml'
    invalid.write_text(json.dumps(doc))
    with pytest.raises(ValueError):
        load_preview(invalid, DIGEST)
    with pytest.raises(ValueError):
        load_preview(CONFIG, 'a'*64)
    preview = PickupPreview(load_preview(CONFIG, DIGEST))
    with pytest.raises(ValueError, match='FRAME_MISMATCH'):
        preview.points(np.zeros((1, 3)), 'livox_frame')
    k = preview.profile.intrinsics
    intr = SimpleNamespace(fx=k[0], fy=k[4], cx=k[2], cy=k[5], height=1, width=3)
    depth = np.array([[0, 1013, 2016]], dtype=np.uint16)
    result = preview.image(depth, intr, CAMERA)
    np.testing.assert_equal(result, np.rint(depth * preview.profile.gain))
    intr.fx += .1
    with pytest.raises(ValueError, match='INTRINSICS'):
        preview.image(depth, intr, CAMERA)
    labels = np.array([[0, LABEL_CARGO, LABEL_ROBOT_ARM]])
    assert not preview.support_depth(depth, labels).any()
    assert depth[0, 1] == 1013
    with pytest.raises(ValueError, match='MASK_MISMATCH'):
        preview.support_depth(depth, None)


def test_optical_correction_once_and_nominal_lidar_unchanged():
    profile = load_preview(CONFIG, DIGEST)
    preview = PickupPreview(profile)
    from scipy.spatial.transform import Rotation
    doc = json.loads(CONFIG.read_text())
    nominal = doc['validity']['recorded']['camera']
    xyz = np.array([[.3, -.4, 1.2], [.1, .2, 1.7]])
    expected = profile.project('camera', xyz, np.eye(4), frame_id=CAMERA)
    projected = Rotation.from_quat(nominal['quaternion_xyzw']).apply(preview.points(xyz, CAMERA))
    np.testing.assert_allclose(projected + nominal['xyz_m'], expected, atol=1e-12)
    for key, value in doc['validity']['recorded']['lidar'].items():
        assert doc['lidar'][key] == value


def test_two_acquisitions_share_only_floor_and_conflict_revokes_old_receipts():
    preview = PickupPreview(load_preview(CONFIG, DIGEST))
    pipeline = PlatformFreeDetector()
    x, y = np.mgrid[-.44:.44:.012, -.37:.37:.012].reshape(2, -1)
    raw = np.column_stack((x, y, np.zeros_like(x)))

    def detect(i, z, offset=0., base=np.eye(4), **gates):
        top = TopSurfaceEstimate(np.zeros(2), z, 0., .5, .35, 1.)
        support = preview.measurement(i, f'box-{i}', i, 1, base)
        return pipeline.update(raw + [0, 0, z], raw + [0, 0, offset],
                               top_surface=top, pickup_support=support, stamp_sec=i*1e-9, **gates)

    assert not detect(1, .21, geometry_ok=False).height_valid
    assert not detect(1, .21, raw_same_stamp=False).height_valid
    assert not detect(1, .21, base=None).height_valid
    assert preview.floor.fit_count == 0
    first = detect(1, .21)
    pipeline.epoch_carry()
    second = detect(2, .26)
    assert first.height_valid and second.height_valid
    assert second.box.height - first.box.height == pytest.approx(.05)
    assert preview.floor.fit_count == preview.floor.issue_count == 1
    receipt = json.loads(preview.receipt(1, 'box-1', 1))
    assert receipt['profile_sha256'] == DIGEST
    assert json.loads(preview.receipt(2, 'box-2', 2))['floor_sha256'] == receipt['floor_sha256']
    with pytest.raises(ValueError):
        preview.receipt(1, 'box-2', 2)
    assert detect(3, .26, .04).support_gate == 'PICKUP_FLOOR_CONFLICT'
    assert detect(4, .26).support_gate == 'PICKUP_FLOOR_RESTART_REQUIRED'
    with pytest.raises(ValueError):
        preview.receipt(2, 'box-2', 2)


def test_uld_view_cannot_initialize_even_with_a_good_floor():
    from luggage_perception.top_support_estimator import TopSupportConfig
    preview = PickupPreview(load_preview(CONFIG, DIGEST), uld_size_xy=(1.5, 2.))
    top = TopSurfaceEstimate(np.zeros(2), .21, 0., .5, .35, 1.)
    x, y = np.mgrid[-.44:.44:.012, -.37:.37:.012].reshape(2, -1)
    floor = np.column_stack((x, y, np.zeros_like(x)))
    config = TopSupportConfig()
    for container, reason in [(None, 'TF_UNAVAILABLE'), (np.eye(4), 'OVERLAPS_ULD')]:
        with pytest.raises(ValueError, match=reason):
            preview.measurement(1, 'first', 1, 1, np.eye(4), container)(floor, top, config)
    assert preview.floor.fit_count == 0
    away = np.eye(4)
    away[0, 3] = 2.
    support = preview.measurement(2, 'first', 1, 1, np.eye(4), away)
    assert support(floor, top, config).reason == 'ok'
    assert preview.floor.issue_count == 1
