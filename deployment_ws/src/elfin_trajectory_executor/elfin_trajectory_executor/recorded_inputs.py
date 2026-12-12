"""Read a rosbag2 manifest without starting ROS or opening a controller."""
from pathlib import Path
import sys

import yaml

from .record_topics import BY_ID


def read_streams(bag):
    path = Path(bag)
    if path.is_file():
        path = path.parent
    info = yaml.safe_load((path / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    return {entry["topic_metadata"]["name"]: (
                entry["topic_metadata"]["type"], entry["message_count"])
            for entry in info["topics_with_message_count"] if entry["message_count"]}


def _has(streams, topic_id):
    spec = BY_ID[topic_id]
    return spec.name in streams and streams[spec.name][0] == spec.msg_type


def replay_inputs(bag):
    """Use one source per sensor. Prefer native messages in mixed debug recordings."""
    streams = read_streams(bag)
    formats = {}
    if not _has(streams, "color_raw") and _has(streams, "color_compressed"):
        formats["color_transport"] = "jpeg"
    if not _has(streams, "depth_raw"):
        if _has(streams, "depth_zstd"):
            formats["depth_transport"] = "zstd"
        elif _has(streams, "depth_compressed"):
            formats["depth_transport"] = "png"
    if BY_ID["livox_cloud"].name not in streams and _has(streams, "livox_zstd"):
        formats["lidar_zstd"] = True
    return formats, _has(streams, "livox_custom")


def check_sensors(bag):
    """Check presence and ROS types, not frame completeness or time alignment."""
    streams = read_streams(bag)
    missing = []
    colors = ("color_raw", "color_compressed")
    depths = ("depth_zstd", "depth_raw", "depth_compressed")
    groups = (colors, ("color_info",), depths, ("depth_info",),
              ("livox_zstd", "livox_cloud", "livox_custom"), ("livox_imu",))
    for group in groups:
        found = [BY_ID[key].name for key in group if _has(streams, key)]
        if not found:
            missing.append(" / ".join(group))
        for name in found:
            print(f"{streams[name][1]:8}  {name}")
    if missing:
        raise ValueError("缺失、空话题或类型不符 " + ", ".join(missing))
    for images, info_id in ((colors, "color_info"), (depths, "depth_info")):
        info = BY_ID[info_id].name
        for key in images:
            name = BY_ID[key].name
            if _has(streams, key) and streams[name][1] != streams[info][1]:
                print(f"注意，图像和内参数量不同，需核对时间戳和发布频率 "
                      f"{name} ({streams[name][1]}) 与 {info} ({streams[info][1]})", file=sys.stderr)


if __name__ == "__main__":
    try:
        check_sensors(sys.argv[1])
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        raise SystemExit(f"传感器检查失败 {exc}") from exc
