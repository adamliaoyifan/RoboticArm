"""Opt-in wire check. Attach only to a running continuous Orin stack."""
import os
import time

import pytest


@pytest.mark.skipif(os.environ.get('ORIN_LIVE_QOS') != '1', reason='needs Orin perception')
def test_label_mask_wire():
    import rclpy
    from rclpy.qos import ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image

    topic = '/luggage/semantic/mask'
    rclpy.init(args=[])
    node = rclpy.create_node('orin_qos_check')
    stamps = set()

    def on_mask(msg):
        if msg.width and msg.height and len(msg.data) == msg.height * msg.step:
            stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))

    node.create_subscription(Image, topic, on_mask, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            if len(stamps) >= 10:
                break
        pubs = node.get_publishers_info_by_topic(topic)
        subs = node.get_subscriptions_info_by_topic(topic)
        print('mask frames', len(stamps))
        for endpoint in pubs + subs:
            print(endpoint.node_name, endpoint.qos_profile.reliability.name)
        assert len(stamps) >= 10
        assert {p.node_name for p in pubs} == {'semantic_segmenter'}
        assert {'luggage_detector', 'semantic_point_filter'} <= {s.node_name for s in subs}
        for endpoint in pubs + subs:
            if endpoint.node_name in ('semantic_segmenter', 'luggage_detector', 'semantic_point_filter'):
                assert endpoint.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
