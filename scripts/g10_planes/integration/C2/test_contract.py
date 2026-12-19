from dataclasses import replace
import json
from pathlib import Path

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image

from luggage_description.pickup_profile import launch_pickup
from luggage_msgs.msg import BoxTopEstimate
from luggage_perception.box_top_output import fill_top_message
from test_box_plane_04 import inputs


def test_measured_geometry_is_bound_to_one_optical_frame():
    yolo, data = inputs()
    yolo.instance_id = '箱-17'
    yolo.header.stamp.nanosec = 321
    depth = Image()
    depth.header.frame_id = yolo.header.frame_id
    depth.header.stamp.sec = yolo.header.stamp.sec
    depth.header.stamp.nanosec = yolo.header.stamp.nanosec
    data = replace(data, depth_msg=depth)

    def receive():
        msg = fill_top_message(BoxTopEstimate(), yolo, yolo.header, 'world', data, .5)
        return deserialize_message(serialize_message(msg), BoxTopEstimate)

    first = receive()
    assert first.valid and first.reason == 'ok'
    assert (first.frame_seq, first.generation, first.instance_id) == (17, 4, '箱-17')
    assert first.header.stamp == yolo.header.stamp
    assert (first.header.frame_id, first.yolo_optical_frame) == ('world', 'camera')
    assert (first.center.x, first.center.y, first.center.z) == (.1, .2, .3)
    assert (first.width, first.depth, first.yaw, first.yaw_valid) == (.6, .4, .25, True)
    assert (first.normal.x, first.normal.y, first.normal.z) == (0., 0., 1.)
    depth.header.stamp.nanosec += 1
    stale = receive()
    assert not stale.valid and stale.reason == 'DETECT_ACQUISITION_MISMATCH'
    assert stale.center.z == stale.width == stale.depth == 0.
    depth.header.stamp.nanosec -= 1
    depth.header.frame_id = 'other'
    assert receive().reason == 'DETECT_ACQUISITION_MISMATCH'


def test_policy_is_resolved_before_node_construction():
    directory = Path('deployment_ws/config')
    camera = directory / 'g10_camera_preview.yaml'
    config = dict(pickup_policy='g10', preview_profile_file=str(camera),
                  preview_profile_sha256=json.loads(camera.read_text())['profile_sha256'],
                  preview_suction_file=str(directory / 'g10_suction.yaml'))

    def resolve(options):
        return launch_pickup(options, environment='replay', camera=True)

    baseline = resolve({})
    assert baseline.scene == 'dynamic' and not baseline.model.measured_foam
    active = resolve(config)
    assert active.model.measured_foam and active.camera_sha256 == config['preview_profile_sha256']
    missing = dict(config)
    del missing['pickup_policy']
    with pytest.raises(ValueError, match='INVALID_PICKUP_CAMERA_PROFILE'):
        resolve(missing)
    with pytest.raises(ValueError, match='EXPLICIT_PREVIEW_SCENE_REQUIRED'):
        resolve(dict(preview_suction_file=config['preview_suction_file']))
    with pytest.raises(ValueError, match='preview digest'):
        resolve(dict(config, preview_profile_sha256='0' * 64))
    with pytest.raises(ValueError, match='CONTACT_MODEL_HASH_MISMATCH'):
        resolve(dict(config, pickup_contact_hash='0' * 64))
