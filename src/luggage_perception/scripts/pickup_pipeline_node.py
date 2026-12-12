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
from semantic_point_filter_node import SemanticPointFilterNode
from luggage_detector_node import LuggageDetector


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mirror", action="store_true")
    parser.add_argument("--d555", choices=["raw", "compressed"])
    options = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=6)
    local = LocalPickup(compatibility_outputs=options.mirror)
    overrides = []
    if options.d555:
        # Only the preprocessor sees raw sensor names, even with wildcard YAML.
        from rclpy.parameter import Parameter
        compressed = options.d555 == "compressed"
        suffix = "/compressed" if compressed else ""
        overrides = [
            Parameter("input.use_compressed", value=compressed),
            Parameter("input.color_image", value="/camera/d555/color/image_raw" + suffix),
            Parameter("input.depth_image", value="/camera/d555/aligned_depth_to_color/image_raw" + suffix),
        ]
    camera = SensorPreprocessorNode(local, parameter_overrides=overrides)
    segmenter = SemanticSegmenterNode(local)
    point_filter = SemanticPointFilterNode(local)
    detector = LuggageDetector(local)
    if detector.pickup_evidence is not None:
        detector.pickup_evidence.attach_camera_inputs(camera)
    nodes = (camera, segmenter, point_filter, detector)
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
        point_filter.shutdown_tf()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
