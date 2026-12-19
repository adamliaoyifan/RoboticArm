import os

import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message


def read(names):
    r = rb.SequentialReader()
    r.open(
        rb.StorageOptions(uri=os.environ["BAG"], storage_id="mcap"),
        rb.ConverterOptions("", ""),
    )
    types = {
        m.name: get_message(m.type)
        for m in r.get_all_topics_and_types()
        if m.name in names
    }
    r.set_filter(rb.StorageFilter(topics=names))
    while r.has_next():
        name, data, _ = r.read_next()
        yield name, deserialize_message(data, types[name])


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds
