"""Check real Humble shutdown ordering in an isolated interpreter."""
import os
import subprocess
import sys

import pytest


@pytest.mark.parametrize('signal_name', ['SIGINT', 'SIGTERM'])
def test_callback_finishes_before_context_shutdown(signal_name):
    pytest.importorskip('rclpy')
    script = """
import os
import signal
import sys
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from luggage_perception.standalone_runtime import perception_runtime

sig = getattr(signal, sys.argv[1])
previous = signal.getsignal(sig)
completed = []
with perception_runtime([]) as spin:
    node = Node('test_ordered_exit')
    pub = node.create_publisher(String, '/test_ordered_exit', 1)
    def stop_during_publish():
        timer.cancel()
        os.kill(os.getpid(), sig)
        pub.publish(String(data='last'))
        completed.append(True)
    timer = node.create_timer(.02, stop_during_publish)
    spin(node, MultiThreadedExecutor(num_threads=2))
    assert completed == [True] and rclpy.ok()
    node.destroy_node()
assert not rclpy.ok()
assert signal.getsignal(sig) == previous
"""
    subprocess.run([sys.executable, '-c', script, signal_name], check=True,
                   env=dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='107'),
                   timeout=12)
