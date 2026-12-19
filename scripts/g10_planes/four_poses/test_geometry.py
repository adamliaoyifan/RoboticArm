"""Check directed geometry, native clearance and production refusal on R1948."""
from collections import Counter
from itertools import product
import json
import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from luggage_description.container_geometry import contains_point
from luggage_description.placement_rotation import UnsupportedPlacementFace, placement_rotation
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.plane_study import select_plane, study_plane
from luggage_planning.placement_prior.requests import _placement_admission, admit_placement_targets

from prescan_input import D, INPUT, dimensions, load, world


@pytest.fixture(scope='module')
def original():
    snapshot, surface = load()
    return snapshot, surface, world()[1]


def _check_sweep(volume, hull, proposal, size, padding, bottom):
    """Project local corners independently and intersect the swept native voxels."""
    window = proposal.window
    signs = np.array(list(product((-1, 1), repeat=3)))
    padded = np.array(size) + (2 * padding, 2 * padding, 0.)
    shape = volume.dimensions_xyz[::-1]
    states = np.frombuffer(volume.states, 'u1').reshape(shape)
    for heading in proposal.headings_deg:
        pose = window.pose(heading)
        matrix = Rotation.from_euler('z', heading, degrees=True).as_matrix()
        if window.depth_up:
            matrix = matrix @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
        observed = Rotation.from_quat(pose.quaternion_xyzw).as_matrix()
        np.testing.assert_allclose(observed, matrix, atol=1e-9)
        nominal = (signs * size / 2) @ matrix.T + pose.translation
        assert nominal[:, 2].min() == pytest.approx(bottom, abs=1e-9)
        assert sum(abs(nominal[:, 2] - bottom) < 1e-9) == 4
        inflated = (signs * padded / 2) @ matrix.T + pose.translation
        rotation = placement_rotation(tuple(-v for v in pose.quaternion_xyzw))
        assert rotation.pose_id == window.pose_id
        np.testing.assert_allclose(rotation.extents(padded), np.ptp(inflated, axis=0), atol=1e-9)
        release = inflated + (0., 0., .05)
        approach = inflated + (0., 0., .20 if window.depth_up else .15)
        assert all(contains_point(hull, p) for p in np.vstack((release, approach)))
        origin, res = volume.origin_container, volume.resolution_m
        low = np.floor((release.min(axis=0) - origin) / res + 1e-9).astype(int)
        high = np.ceil((approach.max(axis=0) - origin) / res - 1e-9).astype(int)
        assert (low >= 0).all() and (high <= volume.dimensions_xyz).all()
        region = tuple(slice(a, b) for a, b in zip(low[::-1], high[::-1]))
        assert (states[region] == 1).all()


@pytest.mark.parametrize('plane', [3, 1])
@pytest.mark.parametrize('label', 'AB')
def test_original_geometry(original, plane, label):
    snapshot, surface, hull = original
    expected = json.loads((D / f'P{plane}-{label}-rank.json').read_bytes())
    padding = yaml.safe_load((INPUT / 'attachment.yaml').read_bytes())['planar_padding_m']
    size = dimensions(label)
    study = study_plane(snapshot, select_plane(surface, plane), size, padding_m=padding,
                        include_depth_up=True)
    upright = [p for p in study.ranked if not p.window.depth_up]
    assert [p.window.key for p in upright] == [r['id'] for r in expected['ranked']]
    assert [p.production_reason for p in upright] == [r['production_reason'] for r in expected['ranked']]
    assert [p.window.key for p in study.shortlist] == expected['shortlist']
    assert study.truncated == expected['truncated']
    assert study.envelope_digest == expected['envelope']
    assert study.depth_up_envelope_digest and study.depth_up_envelope_digest != study.envelope_digest
    assert len(set(p.window.key for p in study.ranked)) == len(study.ranked)

    nx, ny, _ = snapshot.volume.dimensions_xyz
    res = snapshot.volume.resolution_m
    counts = Counter(p.window.pose_id for p in study.ranked)
    by_axis = dict(zip('WDH', size))
    for name in ('WDH', 'DWH', 'WHD', 'HWD'):
        w, d, _ = (math.ceil(by_axis[axis] / res) for axis in name)
        assert counts[name] + sum(study.rejections[name].values()) == (nx-w+1) * (ny-d+1)
        if plane == 1:
            assert counts[name] > 0
        group = [p for p in study.ranked if p.window.pose_id == name]
        for proposal in group[:1] + group[-1:]:
            _check_sweep(snapshot.volume, hull, proposal, size, padding, study.bottom_z_m)

    poses = [p.window.pose(h) for p in study.ranked for h in p.headings_deg]
    details = []
    approved = admit_placement_targets(snapshot.surface, size, poses, volume=snapshot.volume,
                                        on_verdict=details.append, allow_depth_up=False)
    assert len(approved) == len(poses) and not any(approved)
    assert [d['reason'] for d in details] == [
        'nonhorizontal_placement_target' if p.window.depth_up else p.production_reason
        for p in study.ranked for _ in p.headings_deg]
    assert all(p.production_reason == 'nonhorizontal_placement_target'
               for p in study.ranked if p.window.depth_up)


def test_side_candidate_cannot_transfer_to_production(original):
    snapshot, surface, _ = original
    size = dimensions('A')
    padding = yaml.safe_load((INPUT / 'attachment.yaml').read_bytes())['planar_padding_m']
    study = study_plane(snapshot, select_plane(surface, 3), size, padding_m=padding,
                        include_depth_up=True)
    window = next(p.window for p in study.ranked if p.window.depth_up)
    manual = _placement_admission(snapshot.surface, size, snapshot.volume, allow_depth_up=True)
    production = SelectedPoseAdmission(manual.surface, size, volume_verifier=manual.volume, allow_depth_up=False)
    tilted = Rotation.from_euler('xz', (90, 45), degrees=True).as_quat()
    assert production.pose_verdict(window.center, tilted)['reason'] == 'nonhorizontal_placement_target'
    for heading in (window.angle, window.angle + 180):
        yaw = math.radians(heading)
        with pytest.raises(UnsupportedPlacementFace):
            production.candidate(window.center, yaw, depth_up=True)
        candidate = manual.candidate(window.center, yaw, depth_up=True)
        assert manual.check_supported_body(candidate, {}) is None
        assert production(candidate) == 'nonhorizontal_placement_target'
        assert production.check_supported_body(candidate, {}) == 'nonhorizontal_placement_target'
