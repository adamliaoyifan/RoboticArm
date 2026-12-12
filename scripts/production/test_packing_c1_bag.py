from types import SimpleNamespace

import pytest
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from packing_case_bag import _check_transform, _stream_stamp, rebuild_snapshot


def test_transform_progress_uses_measurement_instead_of_mcap_log_time():
    first, second = TransformStamped(), TransformStamped()
    first.header.stamp.sec = 5
    second.header.stamp.sec = 4
    second.header.stamp.nanosec = 39
    frame = SimpleNamespace(topic='/tf', message=TFMessage(transforms=[first, second]),
                            header_stamp_ns=6_000_000_000)
    assert _stream_stamp(frame) == 4_000_000_039


def test_require_recorded_container_pose():
    scene = dict(static_transforms=[dict(parent='world', child='container_link',
                                        translation=[0, 0, 0], rotation_rpy=[0, 0, 0])])
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'world', 'container_link'
    tf.transform.rotation.w = -1.
    _check_transform(scene, [tf])
    with pytest.raises(ValueError, match='AMBIGUOUS'):
        _check_transform(scene, [tf, tf])
    tf.transform.translation.z = 0.1
    with pytest.raises(ValueError, match='TF_MISMATCH'):
        _check_transform(scene, [tf])


@pytest.mark.parametrize('domain,local', [('7', '1'), ('188', '0')])
def test_refuse_public_or_nondedicated_graph_before_reading_bag(monkeypatch, tmp_path, domain, local):
    monkeypatch.setenv('ROS_DOMAIN_ID', domain)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', local)
    with pytest.raises(ValueError, match='DEDICATED_LOCAL_REPLAY_DOMAIN_REQUIRED'):
        rebuild_snapshot({}, data_root=tmp_path, out=tmp_path)
