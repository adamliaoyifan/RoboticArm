"""Read recorded Humble CDR without a ROS graph or a storage plugin."""

from collections import Counter

import yaml
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = {
    "/joint_states": "sensor_msgs/msg/JointState",
    "/livox/lidar": "sensor_msgs/msg/PointCloud2",
    "/tf_static": "tf2_msgs/msg/TFMessage",
    "/tf": "tf2_msgs/msg/TFMessage",
    "/robot_description": "std_msgs/msg/String",
    "/luggage/observation/lidar_points": "sensor_msgs/msg/PointCloud2",
}


def read(bag, names=TOPICS):
    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    files = info["relative_file_paths"]
    if (info["storage_identifier"] != "mcap" or not files
            or sorted(files) != sorted(p.name for p in bag.glob("*.mcap"))):
        raise ValueError("missing, duplicate or unlisted MCAP file")
    types = {name: get_message(TOPICS[name]) for name in names}
    counts = Counter()
    for filename in files:
        with (bag / filename).open("rb") as stream:
            reader = make_reader(stream, validate_crcs=True)
            for schema, channel, record in reader.iter_messages(topics=names):
                topic = channel.topic
                if (schema is None or schema.name != TOPICS[topic]
                        or channel.message_encoding != "cdr"):
                    raise ValueError(f"unexpected ROS type or encoding for {topic}")
                counts[topic] += 1
                yield topic, deserialize_message(record.data, types[topic]), record.log_time
    expected = Counter()
    for entry in info["topics_with_message_count"]:
        metadata = entry["topic_metadata"]
        name = metadata["name"]
        if name in names:
            if (name in expected or metadata["type"] != TOPICS[name]
                    or metadata["serialization_format"] != "cdr"):
                raise ValueError(f"duplicate or invalid topic metadata for {name}")
            expected[name] = entry["message_count"]
    if counts != expected:
        raise ValueError("MCAP topic counts disagree with metadata")


def stamp(msg):
    t = msg.header.stamp
    if not 0 <= t.nanosec < 1_000_000_000:
        raise ValueError("invalid ROS timestamp")
    return t.sec * 1_000_000_000 + t.nanosec
