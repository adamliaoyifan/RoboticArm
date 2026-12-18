"""Actual driver subscription boundary under an unrelated busy callback."""
import threading
import time
import pytest
import rclpy
from rclpy.context import Context
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from luggage_sim_runtime.acquisition_capture import AcquisitionCapture, RGB_TOPIC
from test_operation_sim_driver import driver_module


@pytest.mark.parametrize("reliable", [False, True])
def test_selected_rgb_survives_unrelated_callback_blockage(tmp_path, reliable):
    context = Context()
    rclpy.init(context=context)
    node = Node('selected_capture_control', context=context)
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(node)
    entered, release = threading.Event(), threading.Event()
    node._sensor_callback_groups = []
    node.pickup_capture = AcquisitionCapture()
    node.pickup_capture_active = True
    driver = driver_module().OperationSimDriver
    node.capture_pickup_input = lambda *args: driver.capture_pickup_input(node, *args)
    driver.subscribe_pickup_inputs(node, [(RGB_TOPIC, Image)], reliable_color=reliable)
    def block_unrelated_callback():
        timer.cancel()
        entered.set()
        release.wait(5.)
    timer = node.create_timer(.05, block_unrelated_callback)
    publisher = node.create_publisher(Image, RGB_TOPIC, 5 if reliable else qos_profile_sensor_data)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        assert entered.wait(3.)
        deadline = time.monotonic()+3.
        while publisher.get_subscription_count() != 1 and time.monotonic() < deadline:
            time.sleep(.01)
        assert publisher.get_subscription_count() == 1
        # Same 640x360 RGB and 15Hz cadence as the measured simulator stream.
        for index in range(15):
            msg = Image(height=360, width=640, encoding='rgb8', step=1920, data=bytes(691200))
            msg.header.stamp.sec = 10
            msg.header.stamp.nanosec = index*66_000_000
            publisher.publish(msg)
            time.sleep(1/15)
        receipt = node.pickup_capture.write(tmp_path/'selected', 10_198_000_000,
                                           required_topics=(RGB_TOPIC,))
        assert receipt['selected_acquisition_complete']
        assert receipt['rgb_association']['exact']
        assert not release.is_set()  # The unrelated callback remains blocked.
    finally:
        release.set()
        executor.shutdown()
        thread.join(5.)
        node.destroy_node()
        rclpy.shutdown(context=context)
