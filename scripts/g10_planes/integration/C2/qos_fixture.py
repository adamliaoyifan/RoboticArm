"""Run the original wire test against the three localhost endpoints."""
import os
import subprocess
import sys
import time
from contextlib import ExitStack

import rclpy
from sensor_msgs.msg import Image

from src.luggage_perception.scripts.luggage_detector_node import LuggageDetector
from src.luggage_perception.scripts.semantic_point_filter_node import SemanticPointFilterNode
from src.luggage_perception.scripts.semantic_segmenter_node import SemanticSegmenterNode


def main():
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1" and os.environ["ROS_DOMAIN_ID"] == "171"
    rclpy.init(args=["--ros-args", "-p", "backend:=stub", "-p", "use_semantic:=true"])
    with ExitStack() as stack:
        stack.callback(rclpy.try_shutdown)
        for cls in (SemanticSegmenterNode, SemanticPointFilterNode, LuggageDetector):
            node = cls()
            stack.callback(node.destroy_node)
            if cls is SemanticSegmenterNode:
                segmenter = node
        mask = Image(width=8, height=8, step=8, encoding="mono8", data=bytes(64))
        test = subprocess.Popen(
            [sys.executable, "-B", "-m", "pytest", "-qs", *sys.argv[1:]],
            env=dict(os.environ, ORIN_LIVE_QOS="1"))
        try:
            deadline = time.monotonic() + 100
            while test.poll() is None:
                if time.monotonic() > deadline:
                    raise TimeoutError("mask receiver")
                mask.header.stamp = segmenter.get_clock().now().to_msg()
                segmenter._mask_pub.publish(mask)
                time.sleep(.05)
            return test.returncode
        finally:
            if test.poll() is None:
                test.terminate()
                test.wait(timeout=5)


if __name__ == "__main__":
    sys.exit(main())
