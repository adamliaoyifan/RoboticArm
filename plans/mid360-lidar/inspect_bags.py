#!/usr/bin/python3
"""Inventory indexed MCAP topics without playback or a ROS graph."""
import argparse
import csv
import sys
from collections import Counter
from pathlib import Path

from mcap.reader import make_reader

TOPICS = (
    "/livox/lidar", "/livox/lidar/zstd", "/livox/imu", "/joint_states",
    "/tf", "/tf_static", "/robot_description",
    "/clock_sync/master", "/clock_sync/d555",
    "/camera/d555/color/image_raw", "/camera/d555/color/image_raw/compressed",
    "/camera/d555/color/camera_info", "/camera/d555/aligned_depth_to_color/image_raw",
    "/camera/d555/aligned_depth_to_color/camera_info",
    "/luggage/semantic/yolo_detections", "/luggage/semantic/mask",
    "/luggage/perception/detection_frame", "/luggage/suction_top_domain_v2",
    "/luggage/perception/box_top", "/luggage/observation/lidar_points",
    "/luggage/observation/lidar_status", "/luggage/observation/self_mask_status",
    "/uld_occ_observer/receipts", "/uld_occ_observer/validity",
)


def inventory(path):
    with path.open("rb") as stream:
        summary = make_reader(stream).get_summary()
        if summary is None or summary.statistics is None:
            raise ValueError(f"{path} has no MCAP summary statistics")
        counts = Counter()
        for channel_id, channel in summary.channels.items():
            counts[channel.topic] += summary.statistics.channel_message_counts.get(channel_id, 0)
        if sum(counts.values()) != summary.statistics.message_count:
            raise ValueError(f"{path} has incomplete channel counts")
        return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    paths = parser.parse_args().bags
    if len({p.name for p in paths}) != len(paths):
        parser.error("use distinct filenames")
    bags = [inventory(p) for p in paths]
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["topic", *(p.name for p in paths)])
    for name in [*TOPICS, *sorted(set().union(*bags).difference(TOPICS))]:
        writer.writerow([name, *(b[name] if name in b else "absent" for b in bags)])


if __name__ == "__main__":
    main()
