"""Opt-in localhost-only Humble test of two loads with synthetic domain feedback."""
import json
import os
from collections import deque
from time import monotonic
from types import SimpleNamespace

import pytest


@pytest.mark.skipif(os.getenv('ROS_DOMAIN_ID') != '169' or os.getenv('ROS_LOCALHOST_ONLY') != '1',
                    reason='requires isolated localhost domain 169')
def test_two_arrivals_over_dds():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import String
    from luggage_msgs.msg import SuctionTopDomainV2
    from luggage_perception.cargo_instance_tracker import CargoInstanceTracker, parse_current_box_payload
    from luggage_perception.ros_suction_domain import domain_from_message, domain_to_message
    from luggage_perception.observed_suction_domain import ObservedSuctionDomain
    from arrival import Arrival, PickupIdentity, TOPIC

    rclpy.init(args=[])
    node = rclpy.create_node('packing_preview', use_global_arguments=False)
    peer = rclpy.create_node('g10_test_peer', use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    tracker = CargoInstanceTracker()
    domains = deque(maxlen=8)
    events = []
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topic = '/luggage/suction_top_domain_v2'
    pickup = PickupIdentity(node, {'profile_sha256': 'a'*64})
    identity_publisher = peer.create_publisher(String, pickup.topic, 10)
    publisher = peer.create_publisher(SuctionTopDomainV2, topic, qos_profile_sensor_data)
    node.create_subscription(SuctionTopDomainV2, topic, domains.append, qos_profile_sensor_data)

    def now():
        return node.get_clock().now().nanoseconds

    ports = SimpleNamespace(previous=None, now=now, domains=domains, executor=executor, args=SimpleNamespace(max_age_ms=2000))

    def receive(message):
        payload = json.loads(message.data)
        assert set(payload) == {'schema', 'id', 'generation'} and payload['schema'] == 2
        identity, generation = parse_current_box_payload(payload)
        tracker.set_epoch(generation, identity)
        events.append((identity, generation))
        if identity:
            sample = ObservedSuctionDomain(
                'detected_box', tracker.instance_id, tracker.generation, now(), 'world', 1, 'test',
                (0., 0., .85), (0., 0., 0., 1.), (.8, .6, .3), (1., 0., 0.), (0., 1., 0.),
                (0., 0., 1.), -1., (-.4, -.3), .02, (40, 30), bytes([1])*1200)
            publisher.publish(domain_to_message(sample))
            data = dict(stamp_ns=sample.stamp_ns, instance_id=sample.instance_id, generation=sample.generation,
                        profile_sha256='a'*64, floor_sha256='b'*64)
            identity_publisher.publish(String(data=json.dumps(data)))

    def until(predicate):
        end = monotonic() + 3
        while not predicate() and monotonic() < end:
            executor.spin_once(timeout_sec=.02)
        assert predicate()

    try:
        until(lambda: publisher.get_subscription_count() == 1)
        until(lambda: identity_publisher.get_subscription_count() == 1)
        for index in range(2):
            with Arrival(node) as arrival:
                if index == 0:
                    # Subscribe after publication to exercise transient-local delivery.
                    peer.create_subscription(String, TOPIC, receive, qos)
                with pytest.raises(ValueError, match='CURRENT_BOX_PUBLISHER_CONFLICT'):
                    with Arrival(peer):
                        pytest.fail('second owner admitted')
                feedback = arrival.wait(ports, monotonic()+3)
                measured = domain_from_message(feedback)
                evidence = pickup.bind(ports, feedback, monotonic()+3, {})
                assert evidence['pickup_stamp_ns'] == measured.stamp_ns
                assert evidence['floor_sha256'] == 'b'*64
                assert (measured.instance_id, measured.generation) == (arrival.instance_id, arrival.generation)
                arrival.guard(ports, SimpleNamespace(id='detected_box', header=feedback.header), feedback)
            until(lambda: len(events) == 2*(index+1))
            assert events[-1] == ('', arrival.generation+1)
            assert not tracker.instance_id
            until(lambda: node.count_publishers(TOPIC) == 0)
        assert events[0][0] != events[2][0]
    finally:
        executor.shutdown(timeout_sec=1)
        peer.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
