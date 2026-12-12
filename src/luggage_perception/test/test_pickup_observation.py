"""Check the request protocol through the installed action and service types."""
from concurrent.futures import ThreadPoolExecutor
import time

import pytest

from luggage_perception.pickup_window import PickupWindows, Request


def test_window_identity_and_expiry():
    now = [100]
    sessions = PickupWindows(clock=lambda: now[0])
    identity = ('bag', 5, 2)
    request = Request('a', 'bag', 5, 105, 1.)
    assert sessions.begin(request, ('bag', 4, 2), 100)[0] == 'DETECT_STALE_INSTANCE'
    status, window = sessions.begin(request, identity, 100)
    assert status == 'START'
    assert sessions.begin(request, identity, 100)[0] == 'JOIN'
    assert sessions.begin(Request('a', '', 0, 0, 1.), identity, 100)[0] == 'REQUEST_ID_CONFLICT'
    assert sessions.begin(Request('b', '', 0, 0, 1.), identity, 100)[0] == 'BUSY'
    assert not window.accepts('bag', 5, 106, 105)
    assert not window.accepts('bag', 5, 105, 106)
    assert not window.accepts('bag', 4, 106, 106)
    assert window.accepts('bag', 5, 106, 106)
    assert sessions.invalid_reason(('bag', 5, 3)) == 'OBSERVATION_EPOCH_CHANGED'
    sessions.finish('selected')
    assert sessions.begin(request, identity, 200) == ('COMPLETED', 'selected')
    assert sessions.begin(request, ('bag', 6, 2), 200)[0] == 'EXPIRED'
    now[0] += 31 * 10**9
    assert sessions.begin(request, identity, 200)[0] == 'EXPIRED'


@pytest.mark.parametrize('budget', [0., -1., float('nan'), float('inf')])
def test_invalid_budget_does_not_start_inference(budget):
    sessions = PickupWindows()
    assert sessions.begin(Request('r', '', 0, 0, budget), ('', 0, 0), 1)[0] == 'INVALID_REQUEST'
    assert sessions.active is None


def wait_until(ready):
    deadline = time.monotonic() + 5
    while not ready():
        if time.monotonic() >= deadline:
            raise TimeoutError('response not delivered')
        time.sleep(.01)


def test_observation_wire():
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from luggage_msgs.action import ObservePickup
    from luggage_msgs.msg import DetectionFrame
    from luggage_msgs.srv import DetectLuggage
    from luggage_perception.ros_pickup_observation import PickupObservationServer

    rclpy.init()
    node = rclpy.create_node('pickup_wire_test')
    client_node = rclpy.create_node('pickup_client_test')
    group = ReentrantCallbackGroup()
    server = PickupObservationServer(node, group, lambda: ('box', 1, 0), event_driven=True)
    node.create_service(DetectLuggage, '/test_pickup', server.detect, callback_group=group)
    detect = client_node.create_client(DetectLuggage, '/test_pickup')
    client = ActionClient(client_node, ObservePickup, '/luggage_detector/observe_pickup')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    executor.add_node(client_node)

    def get(future):
        wait_until(future.done)
        return future.result()

    def goal(key, timeout=3.):
        return get(client.send_goal_async(ObservePickup.Goal(request_id=key, timeout_sec=timeout)))

    def observe():
        window = server.windows.active
        frame = DetectionFrame(instance_id='box', generation=1)
        frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(window.lower_ns + 1, 10**9)
        frame.box.header = frame.header
        server.observe(frame, lambda frame: None)

    with ThreadPoolExecutor(max_workers=1) as pool:
        spin = pool.submit(executor.spin)
        try:
            assert client.wait_for_server(timeout_sec=4)
            first = goal('first')
            wait_until(lambda: server.windows.active is not None)
            duplicate = goal('first')
            assert get(goal('other').get_result_async()).result.reason == 'BUSY'
            observe()
            result = get(first.get_result_async()).result
            assert result.success and result.observation_id
            assert get(duplicate.get_result_async()).result == result
            assert get(goal('first').get_result_async()).result == result
            pending = goal('cancel')
            assert get(pending.cancel_goal_async()).goals_canceling
            assert get(pending.get_result_async()).result.reason == 'CANCELED'
            assert get(goal('timeout', .1).get_result_async()).result.reason == 'DETECT_NO_CLOUD'
            request = detect.call_async(DetectLuggage.Request())
            wait_until(lambda: server.windows.active is not None)
            observe()
            assert get(request).success
        finally:
            executor.shutdown()
            spin.result(timeout=3)
            server.destroy()
            client.destroy()
            node.destroy_node()
            client_node.destroy_node()
            rclpy.shutdown()
