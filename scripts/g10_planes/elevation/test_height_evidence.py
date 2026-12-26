"""Behavioral S1 checks. The controlled native tests retain their input windows."""
from dataclasses import replace
from hashlib import sha256
import os
from pathlib import Path

import cv2
import numpy as np
import pytest

from luggage_mapping.height_evidence import build_height_evidence
from luggage_mapping.height_rays import project
from luggage_mapping.surface import freeze
from g10_planes.elevation.held_fixture import (
    CAMERA, INNER, build_observer, camera_frame, deproject, empty_map,
    fixture_calibration, integrate, observe_plate,
)


@pytest.fixture(scope='module')
def owner(tmp_path_factory):
    root = (Path(os.environ['S1_TEST_OUT']) if 'S1_TEST_OUT' in os.environ
            else tmp_path_factory.mktemp('height'))
    root.mkdir(exist_ok=True)
    binary = os.environ.get('S1_OBSERVER') or build_observer(root/'observe_windows')
    return root, binary, empty_map(INNER)


CAL = fixture_calibration()
PLATE = (-.08, -.06, .08, .06, .255)


def exposures(initial, start=1, count=3, *, stations=CAL.stations, surfaces=(PLATE,)):
    return [camera_frame(initial.source, stations[j % len(stations)][1], start+j, surfaces)
            for j in range(count)]


@pytest.fixture(scope='module')
def measured(owner):
    root, binary, initial = owner
    return next(integrate(root/'plate', binary, initial, [exposures(initial)]))


@pytest.mark.parametrize('change, reason', [
    ({'transform': None}, 'ACQUISITION_TF_REQUIRED'),
    ({'stamp_ns': 2}, 'ACQUISITION_TF_REQUIRED'),
    ({'exposure_stamp_ns': 2}, 'EXPOSURE_STAMP_MISMATCH'),
    ({'clock_locked': False}, 'CLOCK_UNLOCKED'),
    ({'depth_scale_m': .1}, 'DEPTH_SCALE_MISMATCH'),
])
def test_sensor_faults(owner, change, reason):
    frame = exposures(owner[2], count=1)[0]
    with pytest.raises(ValueError, match=reason):
        list(project(dict(frame, **change), CAL))


def test_optical_z_distortion_and_near_bypass(owner):
    model = dict(CAMERA, distortion=[.11, -.012, .003, .004, .001])
    k = np.array([[80., 0., 79.5], [0., 80., 79.5], [0., 0., 1.]])
    xyz = np.array([[.16, .08, .4]])
    pixels = cv2.projectPoints(xyz, np.zeros(3), np.zeros(3), k, np.array(model['distortion']))[0]
    assert np.allclose(deproject(model, pixels, [400]), xyz)
    for z, group in ((.299, 'outside_depth'), (.30, 'near_depth'), (.519, 'near_depth'),
                     (.52, 'optical'), (3., 'optical'), (3.01, 'outside_depth')):
        frame = dict(exposures(owner[2], count=1)[0], points_m=[[.45, 0., z]], raw_indices=[1])
        hit, = project(frame, CAL)
        assert hit.range_group == group and hit.eligible == (group == 'optical')


def test_lidar_slant_range_and_point_times(owner):
    model = dict(kind='mid360s')
    calibration = replace(CAL, model_sha256=sha256(freeze(model)).hexdigest())
    f = exposures(owner[2], count=1)[0]
    moved = dict(f['transform'], stamp_ns=2, translation=[-.02, 0., 1.])
    frame = dict(f, lidar_xyz=True, sensor_model=model, raw_indices=[7, 8],
                 points_m=[[.36, 0., .48], [.02, 0., .59]], point_stamps_ns=[1, 2],
                 raw_lidar_m=[[.36, 0., .48], [0., 0., .59]],
                 point_transforms=[f['transform'], moved])
    a, b = project(frame, calibration)
    assert a.eligible and not b.eligible and b.point_container[0] == -.02 and b.raw_index == 8
    with pytest.raises(ValueError, match='ACQUISITION_TF_REQUIRED'):
        list(project(dict(frame, point_stamps_ns=[1, 3]), calibration))
    with pytest.raises(ValueError, match='DESKEW_MISMATCH'):
        list(project(dict(frame, points_m=frame['raw_lidar_m']), calibration))
    with pytest.raises(ValueError, match='POINT_TF_REQUIRED'):
        list(project(dict(frame, point_transforms=[]), calibration))


def test_bound_height_withdrawal_and_no_native_write(measured):
    snapshot, inputs = measured
    raw = snapshot.volume.states
    e = build_height_evidence(snapshot, calibration=CAL, **inputs)
    assert len(e.faces) == 1 and len(e.layers) == 8*6
    assert all(l.qualified and l.views == 2 and l.acquisitions == 3
               and l.low_z_container <= .2511 and l.high_z_container >= .2589
               and len(l.hits) >= 3 for l in e.layers)
    assert raw == snapshot.volume.states and not e.current(snapshot, 'changed')
    for invalid in (replace(CAL, stations=()), replace(CAL, model_sha256='other'),
                    replace(CAL, errors=replace(CAL.errors, common_m=None))):
        untrusted = build_height_evidence(snapshot, calibration=invalid, **inputs)
        assert all(not l.qualified and l.high_z_container is None for l in untrusted.layers)
    # Duplicate frame, changed point and mixed source must never renew votes.
    frames = inputs['frames']
    for bad in ([frames[0]]*3, [dict(frames[0], raw_indices=[0]), *frames[1:]]):
        with pytest.raises(ValueError, match='RECEIPT_MISMATCH'):
            build_height_evidence(snapshot, calibration=CAL, **dict(inputs, frames=bad))
    with pytest.raises(ValueError, match='MAP_SOURCE_MISMATCH'):
        build_height_evidence(replace(snapshot, source=inputs['start']), calibration=CAL, **inputs)


def test_stationary_camera_and_multiple_heights(owner):
    root, binary, initial = owner
    repeated = exposures(initial, stations=CAL.stations[:1])
    frames = exposures(initial, start=4)
    # This short-range obstruction is outside the eligible fit. Keep all hits.
    frame = camera_frame(initial.source, (0., 0., 1.), 7, [(*PLATE[:4], .61)])
    windows = [repeated, frames+[frame]]
    first, second = integrate(root/'conflict', binary, initial, windows)
    stationary = build_height_evidence(first[0], calibration=CAL, **first[1])
    assert all(not l.qualified and l.views == 1 for l in stationary.layers)
    mixed = build_height_evidence(second[0], calibration=CAL, **second[1])
    assert len(mixed.layers) == 2*len(stationary.layers) and not mixed.faces
    assert all(not l.qualified and l.latest_conflict and l.raw_high_z_container == .61
               for l in mixed.layers)
    assert any(l.latest_conflict.range_group == 'near_depth' for l in mixed.layers)


def test_no_hole_completion_or_instance_merge(owner):
    root, binary, initial = owner
    frames = exposures(initial, surfaces=((-0.08, -.06, -.02, .06, .255),
                                          (.02, -.06, .08, .06, .255)))
    for frame in frames:
        frame['instance_ids'] = ['A' if y < 0 else 'B' for x, y, z in frame['points_m']]
    snapshot, inputs = next(integrate(root/'gap', binary, initial, [frames]))
    e = build_height_evidence(snapshot, calibration=CAL, **inputs)
    assert len(e.faces) == 4
    assert all(l.x not in (29, 30) for l in e.layers)
    assert all(len({e.layers[i].instance_id for i in face.indices}) == 1 for face in e.faces)


def test_ideal_plate_and_quantization_limit(owner):
    root, binary, _ = owner
    kwargs = dict(bounds_xy_container=PLATE[:4], z_container=.25975, instance_id='fixed')
    snapshot, e = observe_plate(root/'ideal', binary, absolute_error_m=.0005, **kwargs)
    assert snapshot.surface.record()['surface_z_container'][30][30] == pytest.approx(.26)
    assert len(e.layers) == 48
    assert all(l.qualified and l.instance_id == 'fixed' and
               (l.low_z_container, l.high_z_container) == pytest.approx((.25925, .26025))
               for l in e.layers)
    with pytest.raises(ValueError, match='BELOW_DEPTH_QUANTIZATION'):
        observe_plate(root/'too-small', binary, absolute_error_m=.0001, **kwargs)


def test_remove_step_expires_earlier_observations(owner):
    root, binary, initial = owner
    windows = [exposures(initial), exposures(initial, 4, surfaces=(PLATE, (0., -.06, .08, .06, .28))),
               exposures(initial, 7, 9)]
    phases = list(integrate(root/'sequence', binary, initial, windows))
    before, step, after = [build_height_evidence(s, calibration=CAL, **i) for s, i in phases]
    assert len({p.source.content_sha256 for p in (before, step, after)}) >= 2
    assert len(step.faces) == 2 and any(l.z_container > .27 and l.qualified for l in step.layers)
    assert not step.current(phases[-1][0], CAL.digest)
    assert all(l.qualified and l.z_container < .26 and l.latest_stamp_ns == 15 for l in after.layers)
    with pytest.raises(ValueError, match='INCOMPLETE_OBSERVATION_WINDOW'):
        build_height_evidence(phases[-1][0], calibration=CAL, **phases[1][1])


def test_fixture_calibration_cannot_authorize_other_sources(owner):
    root, binary, initial = owner
    other = replace(initial, source=replace(initial.source, scene_revision='other-map'))
    snapshot, inputs = next(integrate(root/'unqualified', binary, other, [exposures(other)]))
    evidence = build_height_evidence(snapshot, calibration=CAL, **inputs)
    assert len(evidence.layers) == 48 and not evidence.faces
    assert all('NO_FIELD_CALIBRATION' in l.reasons and l.low_z_container is None
               and l.high_z_container is None for l in evidence.layers)
