#!/usr/bin/env python3
"""Run the pickup stages with their original node names and scoped YAML."""
import argparse

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.utilities import remove_ros_args

from luggage_perception.allocator_maintenance import start_malloc_trim_timer
from luggage_perception.local_pickup import LocalPickup
from sensor_preprocessor_node import SensorPreprocessorNode, start_publisher
from semantic_segmenter_node import SemanticSegmenterNode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mirror", action="store_true")
    options = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=6)
    local = LocalPickup(compatibility_outputs=options.mirror)
    camera = SensorPreprocessorNode(local)
    segmenter = SemanticSegmenterNode(local)
    nodes = (camera, segmenter)
    for node in nodes:
        executor.add_node(node)
    camera._trim_stop = start_malloc_trim_timer()
    stop, publisher = start_publisher(camera)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop.set()
        publisher.join(timeout=2)
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
