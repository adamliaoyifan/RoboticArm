"""Any of the three sensor callbacks can complete a waiting exact join."""

import itertools
import threading
from collections import Counter
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import Image

from semantic_point_filter_node import SemanticPointFilterNode
from luggage_perception.stamp_ring_buffer import CameraTimeline


def sensor():
    node = SemanticPointFilterNode.__new__(SemanticPointFilterNode)
    node._lock = threading.Lock()
    node._camera = CameraTimeline()
    node._tracker = NS(generation=1, instance_id="case", source="measure")
    node._depths, node._masks, node._instances = {}, {}, {}
    node._counts = Counter()
    node._join_stamps = Mock()
    node._publish_stats = Mock()
    node._filter = object()
    node._buffer_maxlen, node._max_join_lag_ns = 15, 1_000_000_000
    node._last_depth_frame = "camera"
    completed = []

    def process(depth, mask, instance, filt, acquire):
        assert not node._lock.locked()
        assert depth.header.stamp == mask.header.stamp == instance.header.stamp
        completed.append(depth.header.stamp.nanosec)

    node._process_joined = process
    node._on_instance(image(1))  # This stream advertises instance masks.
    return node, completed


def image(ns):
    msg = Image()
    msg.header.stamp.sec = 2
    msg.header.stamp.nanosec = ns
    return msg


@pytest.mark.parametrize("order", list(itertools.permutations(("depth", "mask", "instance"))))
def test_final_input_completes_join_without_another_frame(order):
    node, completed = sensor()
    for kind in order:
        getattr(node, "_on_" + kind)(image(10))
    assert completed == [10]
    node._on_instance(image(10))
    assert completed == [10]


def test_wrong_stamp_or_cleared_epoch_cannot_complete_join():
    node, completed = sensor()
    node._on_depth(image(10))
    node._on_mask(image(10))
    node._on_instance(image(11))
    assert not completed
    node._clear_joins()
    node._on_instance(image(10))
    assert not completed
