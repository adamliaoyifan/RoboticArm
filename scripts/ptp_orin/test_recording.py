import csv
import json
import struct
import sys

from mcap.writer import Writer
import pytest
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState, PointCloud2, PointField
import yaml

from report import analyze, main

EPOCH = 1_700_000_000_000_000_000
MS = 1_000_000


def capture(path, *, header_offset=0, count=1):
    fields = [PointField(name=k, offset=i, datatype=t, count=1)
              for k, i, t in (("x", 0, 7), ("y", 4, 7), ("z", 8, 7),
                              ("line", 17, 2), ("timestamp", 18, 8))]
    data = b"".join(struct.pack("<fff5xBd", x, 0., 0., 2, EPOCH + ms*MS)
                    for x, ms in [(1., 0), (0., 102), (1., 24)])
    cloud = PointCloud2(height=1, width=3, fields=fields, point_step=26,
                        row_step=len(data), data=data)
    cloud.header.frame_id = "livox_frame"
    cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(EPOCH + header_offset, 10**9)
    info = []
    name = "capture.mcap"
    with (path/name).open("wb") as f:
        writer = Writer(f)
        writer.start(profile="ros2")

        def channel(topic, msg_type, n):
            typename = "sensor_msgs/msg/" + msg_type
            meta = dict(name=topic, type=typename, serialization_format="cdr")
            info.append(dict(topic_metadata=meta, message_count=n))
            schema = writer.register_schema(typename, "ros2msg", b"")
            return writer.register_channel(topic, "cdr", schema)

        lidar = channel("/livox/lidar", "PointCloud2", count)
        joints = channel("/joint_states", "JointState", 7)
        joint = JointState(name=[f"elfin_joint{i}" for i in range(1, 7)], position=[0.]*6)
        for ms in range(0, 121, 20):
            if ms == 120:
                at = EPOCH + 111*MS
                writer.add_message(lidar, at, serialize_message(cloud), at)
            at = EPOCH + ms*MS
            joint.header.stamp.sec, joint.header.stamp.nanosec = divmod(at, 10**9)
            writer.add_message(joints, at, serialize_message(joint), at)
        writer.finish()
    details = dict(storage_identifier="mcap", relative_file_paths=[name],
                   topics_with_message_count=info)
    (path/"metadata.yaml").write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=details)))


def test_interleaved_zero_return_controls_scan_end(tmp_path, capsys, monkeypatch):
    capture(tmp_path)
    trace = tmp_path/"scans.csv"
    monkeypatch.setattr(sys, "argv", ["report", str(tmp_path), "--joint-hz", "50",
                                     "--diagnostics", str(tmp_path), "--trace", str(trace)])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    report = json.loads(capsys.readouterr().out)
    assert report["lidar_ptp"]["state"] == report["host_phc"]["state"] == "UNKNOWN"
    assert report["scans_with_point_time_inversions"] == report["scans_over_100ms"] == 1
    assert report["joint_coverage"] == {"covered": 1}
    last = int(float(EPOCH + 102*MS))
    assert report["log_minus_last_point_ms"]["p50"] == (EPOCH + 111*MS - last) / MS
    assert report["lidar"]["log_minus_header_ms"]["p50"] == 111
    with trace.open() as f:
        row, = csv.DictReader(f)
    assert int(row["last_ns"]) == last
    assert int(row["max_joint_gap_ns"]) == 20*MS
    with pytest.raises(FileExistsError):
        analyze(tmp_path, 50, trace=trace)


@pytest.mark.parametrize("defect,match", [
    (dict(header_offset=MS), "invalid point stamps"),
    (dict(count=2), "counts disagree"),
])
def test_inconsistent_recording(tmp_path, defect, match):
    capture(tmp_path, **defect)
    with pytest.raises(ValueError, match=match):
        analyze(tmp_path, 50)


def test_callback_is_separate_from_log_and_does_not_cross_restarts(tmp_path):
    capture(tmp_path)
    arrivals = tmp_path/"arrivals.csv"
    observed = EPOCH + 114*MS
    header = "epoch,header_ns,callback_ns,monotonic_ns\n"
    sample = f"1,{EPOCH},{observed},5000000000\n"
    arrivals.write_text(header+sample)
    trace = tmp_path/"scans.csv"
    result = analyze(tmp_path, 50, trace=trace, arrivals=arrivals)
    assert result["callbacks"]["paired"] == 1
    assert result["callbacks"]["callback_minus_log_ms"]["p50"] == 3
    with trace.open() as f:
        row, = csv.DictReader(f)
    assert int(row["callback_ns"]) == observed
    for extra in [f"1,{EPOCH},{observed},6000000000\n",
                  f"2,{EPOCH+100*MS},{observed+100*MS},5100000000\n"]:
        arrivals.write_text(header+sample+extra)
        result = analyze(tmp_path, 50, arrivals=arrivals)
        assert result["callbacks"]["paired"] == 0
        assert result["callbacks"]["callback_minus_log_ms"] is None
    arrivals.write_text(header)
    assert analyze(tmp_path, 50, arrivals=arrivals)["callbacks"]["unpaired_scans"] == 1
