"""Read-only replay and refusal tests for S20 optical acquisition boundaries."""
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import pytest

from packing_sensor_reference import (
    DEPTH, LIDAR, Exposure, MountedSensors, Request, pickup_frames, pickup_receipt,
    render_lidar, validate_scan,
)
from research.packing_newton.sensors.render import VIEWS, World
from research.packing_newton.sensors.wrist.measurement import measured_region


ROOT = Path(__file__).resolve().parents[2]
JOINTS = json.loads((ROOT / 'research/packing_newton/fixtures/sensors/joints.json').read_text())


@pytest.fixture(scope='module')
def model():
    scene = json.loads((ROOT / 'research/packing_newton/fixtures/manifest.json').read_text())['scene']
    return MountedSensors(scene)


@pytest.fixture(scope='module')
def samples(model):
    request = Request('recording', 'incoming', 3, 0, 30.)
    frames = tuple(pickup_frames(model, request, 7, JOINTS['pickup'], (.50, .32, .22)))
    return request, frames


def test_lidar_motion_and_missing_echo_never_clears_unknown(model):
    planes = np.array([[0., 0., 1., -.53], [0., 0., -1., 2.117],
                       [1., 0., 0., .745], [-1., 0., 0., .745],
                       [0., 1., 0., .985], [0., -1., 0., .985],
                       [0., 0., 1., -.53]])
    world = World('fixture', planes, np.array([[.2, .2, .1]]), np.empty((0, 7)),
                  np.array([[0., 0., .58, 0., 0., 0., 1.]]))
    frames = []
    for index, (row, (_, origin)) in enumerate(zip(JOINTS['lidar'], VIEWS)):
        exp = Exposure('world', 7, row['stamp_ns'], row['stamp_ns'], row['joints_rad'])
        frame = render_lidar(exp, model, model.container_from_base, world, released=index > 0)
        assert np.allclose(frame.origin_container, origin, atol=1e-8, rtol=0)
        assert bool((frame.structure_terminal == 0).any()) == (index > 0)
        frames.append(frame)
    validate_scan(frames)
    missing = render_lidar(exp, model, model.container_from_base, world, released=True, max_range_m=.01)
    assert not len(missing.points_um)
    with pytest.raises(ValueError, match='NO_LIDAR_ECHO'):
        validate_scan([missing])
    with pytest.raises(ValueError, match='ROUTE'):
        validate_scan([frames[0], replace(frame, exposure=replace(exp, map_generation=8))])


def test_exposure_requires_synchronous_joint_transform(model):
    q = JOINTS['pickup']['joints_rad']
    with pytest.raises(ValueError, match='STALE_SENSOR_TF'):
        Exposure('request', 1, 15, 14, q)
    with pytest.raises(ValueError, match='WRONG_SENSOR_FRAME'):
        Exposure('request', 1, 15, 15, q, DEPTH).transform(model, model.world_from_base, LIDAR)


@pytest.mark.parametrize('damage', ['wrong_frame', 'unaligned', 'request', 'generation', 'history'])
def test_exact_acquisition_refuses_bad_inputs(model, samples, damage):
    request, frames = samples
    first = frames[0]
    if damage == 'wrong_frame':
        first = replace(first, exposure=replace(first.exposure, frame_id=LIDAR))
    if damage == 'unaligned':
        first = replace(first, rgb_stamp_ns=first.rgb_stamp_ns + 1)
    if damage == 'request':
        request = replace(request, request_id='other')
    if damage == 'history':
        frames = frames[:-1]
    with pytest.raises(ValueError):
        pickup_receipt([first, *frames[1:]], request, map_generation=8 if damage == 'generation' else 7,
                       model=model, world_from_base=model.world_from_base)


def test_measured_history_and_ranking_replay_without_render_labels(model, samples):
    request, frames = samples
    kwargs = dict(model=model, world_from_base=model.world_from_base, map_generation=7)
    before = pickup_receipt(frames, request, **kwargs)
    assert before['candidate_ids'] and len(before['support_history']) == 5
    assert before['stamp_ns'] == frames[-1].exposure.stamp_ns
    # The production component erodes the mask before fitting. The observed
    # footprint must reflect that crop even for a clean, horizontal top.
    width, depth, height = before['dimensions']
    assert 0 < depth < .32 < width < .50
    assert abs(height - .22) < .0001
    recolored = [replace(f, rgb=np.zeros_like(f.rgb)) for f in frames]
    assert pickup_receipt(recolored, request, **kwargs) == before
    with pytest.raises(ValueError, match='NO_PICKUP_DEPTH_STEP'):
        measured_region(np.zeros_like(frames[-1].depth_mm))
