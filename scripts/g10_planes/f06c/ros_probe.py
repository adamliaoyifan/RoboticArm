"""Passive graph checks and a same-size, localhost ROS round trip."""
from hashlib import sha256
import json
import os
from pathlib import Path
from time import monotonic_ns
import sys

import rclpy
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterValue, ParameterType
from rclpy.serialization import serialize_message


def require_isolation():
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1'
    assert os.environ['ROS_DOMAIN_ID'] in ('169', '171')
    assert rclpy.get_rmw_implementation_identifier() == 'rmw_fastrtps_cpp'


def interfaces(root):
    require_isolation()
    rclpy.init()
    node = rclpy.create_node('study_discovery')
    try:
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=.05)
        graph = sorted(node.get_service_names_and_types())
        assert node.get_node_names() == ['study_discovery'], node.get_node_names()
        assert not any('study/' in service for service, _ in graph)
        folder = Path(root)/'install/luggage_msgs/share/luggage_msgs'
        names = ('srv/PrepareJointOperationV2.srv', 'srv/CheckPreparedOperationV2.srv',
                 'action/ExecuteJointOperationV2.action')
        files = {name: sha256((folder/name).read_bytes()).hexdigest() for name in names}
        print(json.dumps(dict(graph=graph, interfaces=files), sort_keys=True))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def loopback(request_size, response_size, count):
    require_isolation()
    rclpy.init()
    node = rclpy.create_node('study_probe')
    try:
        payload = GetParameters.Request(names=[''])
        answer = GetParameters.Response(values=[ParameterValue(type=ParameterType.PARAMETER_STRING)])
        payload.names = ['x'*(request_size-len(serialize_message(payload)))]
        # ParameterValue has trailing variable arrays aligned to four bytes.
        answer.values[0].string_value = 'x'*(response_size-len(serialize_message(answer)))
        assert len(serialize_message(payload)) == request_size
        assert len(serialize_message(answer)) == response_size
        node.create_service(GetParameters, '/study_test/echo', lambda q, r: answer)
        client = node.create_client(GetParameters, '/study_test/echo')
        assert client.wait_for_service(10)
        times = []
        for _ in range(count+1):
            start = monotonic_ns()
            future = client.call_async(payload)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
            elapsed = monotonic_ns()-start
            assert future.done() and future.result() == answer
            times.append(elapsed)
        return times[1:]
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    interfaces(sys.argv[1])
