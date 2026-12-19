"""Synthetic Humble CDR recordings. These tests never start a ROS graph."""

import json
import math
import struct
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import pytest
import yaml
from geometry_msgs.msg import TransformStamped
from mcap.writer import Writer
from rclpy.serialization import serialize_message
from rosidl_runtime_py import get_interface_path
from sensor_msgs.msg import JointState, PointCloud2, PointField
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

import integrity
import qualification as u1

HERE = Path(__file__).resolve().parent
EPOCH = 1_790_000_000_000_000_000
DURATION = 400_000_000
END = EPOCH + 6 * DURATION


def transform(parent, child, x=0., z=0.):
    msg = TransformStamped(child_frame_id=child)
    msg.header.frame_id = parent
    msg.transform.translation.x = x
    msg.transform.translation.z = z
    msg.transform.rotation.w = 1.
    return msg


def model(defect):
    base = "elfin_base_link"
    static = [transform("world", "container_link", 0.1, 0.1),
              transform("world", base, 0.1, 0.545),
              transform("link6", "livox_frame", 0.052 if defect == "extrinsics" else 0.012)]
    joints = [
        f'<joint name="base" type="fixed"><parent link="world"/><child link="{base}"/>'
        '<origin xyz="0.1 0 0.545"/></joint>',
        '<joint name="mount" type="fixed"><parent link="link6"/><child link="livox_frame"/>'
        '<origin xyz="0.012 0 0"/></joint>',
    ]
    dynamic = []
    parent = base
    for i in range(1, 7):
        child = f"link{i}"
        joints.append(f'<joint name="elfin_joint{i}" type="revolute"><parent link="{parent}"/>'
                      f'<child link="{child}"/><axis xyz="0 1 0"/></joint>')
        dynamic.append(transform(parent, child))
        parent = child
    return String(data="<robot>" + "".join(joints) + "</robot>"), TFMessage(transforms=static), TFMessage(transforms=dynamic)


def angle(t, defect):
    # Piecewise linear with a speed change at a measured sample.
    pair, dt = divmod(t - EPOCH, 2 * DURATION)
    fast = 0.08 if defect == "same_speed" else 0.18
    return (pair * DURATION * (0.08 + fast) + min(dt, DURATION) * 0.08
            + max(0, dt - DURATION) * fast) * 1e-9


def cloud(start, phase, speed, defect):
    fields = [PointField(name=name, offset=offset, datatype=kind, count=1)
              for name, offset, kind in [("x", 0, 7), ("y", 4, 7), ("z", 8, 7),
                                         ("line", 17, 2), ("timestamp", 18, 8)]]
    data = bytearray()

    def point(x, y, z, line):
        t = start + (len(data) // 26 % 80) * 1_000_000
        # Independent inverse of the synthetic rig. First joint rotates about
        # Y, optical centre is 12 mm along the rotated wrist X axis.
        a = angle(t, defect)
        c, s = math.cos(a), math.sin(a)
        x_raw = c*x - s*(z - 0.445) - 0.012
        z_raw = s*x + c*(z - 0.445)
        data.extend(struct.pack("<fff5xBd", x_raw, y, z_raw, line, t))

    for col in range(30):
        x, y = 0.515 + 0.020 * (col % 6), 0.035 + 0.014 * (col // 6)
        z = 0.025 if phase == "step" else 0.
        if phase == "step" and defect == "flat":
            z = 0.
        if phase == "removed" and defect == "persistent" and col == 0:
            z = 0.025
        if phase == "plate" and defect == "edge":
            y = 0.248
        if defect == "missing_fast" and speed == "fast":
            y = 0.4
        point(x, y, z, 1)
        point(x, y, z, 3)
        if defect == "disjoint":
            point(x + 0.76, y, z, 1)
            point(x + 0.76, y, z, 3)
        if phase == "plate" and defect == "near_bias":
            point(0.045 + 0.012 * (col % 6), 0.01 * (col // 6), 0.025, 1)
    point(0.565, -0.105, 0., 2)  # surrounding plate in the same cell
    if defect == "disjoint":
        point(1.325, -0.105, 0., 2)
    msg = PointCloud2(width=len(data) // 26, height=1, fields=fields,
                      point_step=26, row_step=len(data), data=bytes(data))
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(start, 10**9)
    msg.header.frame_id = "livox_frame"
    return msg


def write_bag(bag, defect):
    bag.mkdir()
    description, static, dynamic = model(defect)
    messages = [(EPOCH, "/robot_description", description), (EPOCH, "/tf_static", static),
                (EPOCH, "/tf", dynamic), (EPOCH, "/luggage/observation/lidar_points", PointCloud2())]
    if defect == "duplicate":
        messages.append(messages[0])
    for t in range(EPOCH, END + 1, 20_000_000):
        msg = JointState(name=integrity.JOINTS, position=[angle(t, defect)] + [0.] * 5)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t, 10**9)
        messages.append((t, "/joint_states", msg))
    for i, (phase, speed) in enumerate(integrity.WINDOWS):
        for j in range(3):
            t = EPOCH + i * DURATION + j * 100_000_000
            messages.append((t + 95_000_000, "/livox/lidar", cloud(t, phase, speed, defect)))

    counts = Counter()
    with (bag / "capture.mcap").open("wb") as fp:
        writer = Writer(fp)
        writer.start(profile="ros2")
        channels = {}
        for topic, name in integrity.TOPICS.items():
            schema = writer.register_schema(name, "ros2msg", Path(get_interface_path(name)).read_bytes())
            channels[topic] = writer.register_channel(topic, "cdr", schema)
        for t, topic, message in sorted(messages, key=lambda m: m[0]):
            if topic != defect:
                writer.add_message(channels[topic], t, serialize_message(message), t)
                counts[topic] += 1
        writer.finish()
    topics = []
    for k, n in counts.items():
        metadata = dict(name=k, type=integrity.TOPICS[k], serialization_format="cdr")
        topics.append(dict(topic_metadata=metadata, message_count=n))
    info = dict(storage_identifier="mcap", relative_file_paths=["capture.mcap"],
                topics_with_message_count=topics)
    (bag / "metadata.yaml").write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=info)))


def session(tmp_path, defect=None):
    folder = tmp_path / "capture"
    folder.mkdir()
    write_bag(folder / "bag", defect)
    for topic, node, byte in (("robot_description", "robot_state_publisher", "01"),
                              ("joint_states", "telemetry", "02")):
        kind = integrity.TOPICS["/" + topic]
        for when in ("before", "after"):
            (folder / f"{topic}.{when}.txt").write_text(
                f"Type: {kind}\n\nPublisher count: 1\n\nNode name: {node}\nNode namespace: /\n"
                f"Topic type: {kind}\nEndpoint type: PUBLISHER\nGID: {'.'.join([byte]*24)}\n"
                "QoS profile:\n  Reliability: RELIABLE\n\nSubscription count: 0\n")
    (folder / "calibration").mkdir()
    (folder / "calibration/scene.yaml").write_text("revision: 1\n")
    rows = ["phase,speed,lower_ns,upper_ns"]
    for i, (phase, speed) in enumerate(integrity.WINDOWS):
        t = EPOCH + i * DURATION
        rows.append(f"{phase},{speed},{t},{t + DURATION}")
    (folder / "windows.csv").write_text("\n".join(rows) + "\n")
    (folder / "ptp.csv").write_text((HERE / "ptp.csv").read_text() + "".join(
        f"{t},1,123,livox_ptp:TEST\n" for t in range(EPOCH, END+1, 100_000_000)))
    (folder / "truth.csv").write_text(
        (HERE / "truth.csv").read_text().splitlines()[0] +
        "\nplate,-100,-200,0,750,-200,0,750,250,0,-100,250,0,1,survey\n"
        "step,490,20,25,650,20,25,650,120,25,490,120,25,1,survey\n")
    if defect == "disjoint":
        truth = folder / "truth.csv"
        truth.write_text(truth.read_text().replace("750,", "1500,").replace("650,", "1450,"))
    return folder, folder / "bag", folder / "check"


def test_serialized_humble_gate(tmp_path):
    args = session(tmp_path)
    subprocess.run([sys.executable, HERE / "integrity.py", *args], check=True)
    manifest = args[-1] / "SHA256SUMS"
    subprocess.run(["sha256sum", "-c", manifest], check=True)
    digest = integrity.sha256(manifest)
    raw = subprocess.check_output([sys.executable, HERE / "qualification.py", *args,
                                   "--manifest-sha256", digest])
    report = json.loads(raw)
    assert report["schema"] == "elfin.u1.qualification/1"
    assert report["manifest_sha256"] == digest
    assert report["verdict"] == "PASS"
    assert report["qualified_envelope"] == [dict(range_m=[0.6, 0.9], incidence_deg=[30, 60])]
    assert Counter(c["verdict"] for c in report["cells"]) == {"PASS": 1, "NOT_EVALUATED": 14}
    cell = report["cells"][7]
    for speed in ("slow", "fast"):
        scores = cell["windows"]
        pairs = scores["plate_" + speed]["line_comparison"]
        assert pairs["columns"] == 30 and pairs["pairs"] == 90
        assert pairs["line_1_minus_3"]["abs_p95_mm"] < 0.001
        assert scores["step_" + speed]["step_height_mm"] == pytest.approx(25, abs=0.001)
        assert scores["removed_" + speed]["persistent_columns"] == 0
        for phase in ("plate", "step", "removed"):
            assert scores[phase + "_" + speed]["interior"]["abs_p95_mm"] < 0.001


@pytest.mark.parametrize("defect,expected", [
    ("flat", "FAIL"), ("persistent", "FAIL"), ("extrinsics", "FAIL"),
    ("edge", "NOT_EVALUATED"), ("missing_fast", "NOT_EVALUATED"),
    ("same_speed", "NOT_EVALUATED"), ("near_bias", "PASS"),
])
def test_injections(tmp_path, defect, expected):
    args = session(tmp_path, defect)
    assert not integrity.main(*args)
    report = u1.qualify(*args)
    assert report["verdict"] == expected
    if defect == "near_bias":
        assert report["cells"][0]["verdict"] == "FAIL"
        assert report["cells"][0]["windows"]["plate_slow"]["plane"]["signed_median_mm"] > 24
        assert report["qualified_envelope"] == [dict(range_m=[0.6, 0.9], incidence_deg=[30, 60])]
    else:
        assert report["qualified_envelope"] == []
    if defect == "persistent":
        score = report["cells"][7]["windows"]["removed_fast"]
        assert score["restored_plane"]["abs_p95_mm"] < 0.001
        assert score["failures"] == ["persistent high surface"]
    if defect == "flat":
        assert "step height" in report["cells"][7]["windows"]["step_slow"]["failures"]
    if defect == "edge":
        score = report["cells"][7]["windows"]["plate_fast"]
        assert score["edge"]["count"] == 180 and score["line_comparison"]["columns"] == 0


@pytest.mark.parametrize("defect", [*integrity.TOPICS, "duplicate"])
def test_required_recorded_topics(tmp_path, defect):
    args = session(tmp_path, defect)
    assert integrity.main(*args)
    assert u1.qualify(*args)["verdict"] == "FAIL"


@pytest.mark.parametrize("change", ["missing", "duplicate", "wrong", "switched", "missing_gid"])
def test_publisher_provenance(tmp_path, change):
    args = session(tmp_path)
    path = args[0] / "robot_description.after.txt"
    original = path.read_text()
    if change == "missing":
        path.unlink()
    else:
        path.write_text({
            "duplicate": original.replace("Publisher count: 1", "Publisher count: 2"),
            "wrong": original.replace("robot_state_publisher", "other"),
            "switched": original.replace("01.", "02."),
            "missing_gid": original.replace("GID:", "unknown:"),
        }[change])
    assert integrity.main(*args)
    assert "publisher" in str(u1.qualify(*args)["errors"])


@pytest.mark.parametrize("target", ["bag/capture.mcap", "bag/metadata.yaml", "calibration/scene.yaml",
                                    "truth.csv", "ptp.csv", "windows.csv", "check/result.json",
                                    "robot_description.after.txt"])
def test_tampering(tmp_path, target):
    args = session(tmp_path)
    assert not integrity.main(*args)
    with (args[0] / target).open("ab") as stream:
        stream.write(b" ")
    report = u1.qualify(*args)
    assert report["verdict"] == "FAIL" and "SHA256SUMS mismatch" in report["errors"][0]


def test_freeze_inventory_and_external_pin(tmp_path):
    args = session(tmp_path)
    assert not integrity.main(*args)
    assert u1.qualify(*args, manifest_sha256="0" * 64)["verdict"] == "FAIL"
    path = args[-1] / "SHA256SUMS"
    path.write_text("\n".join(path.read_text().splitlines()[1:]))
    assert "inventory" in u1.qualify(*args)["errors"][0]


def test_missing_speed_window(tmp_path):
    args = session(tmp_path)
    marks = args[0] / "windows.csv"
    marks.write_text("\n".join(marks.read_text().splitlines()[:-1]))
    assert integrity.main(*args)
    assert u1.qualify(*args)["verdict"] == "NOT_EVALUATED"


def test_truth_warning(tmp_path):
    args = session(tmp_path)
    path = args[0] / "truth.csv"
    path.write_text(path.read_text().replace(",1,survey", ",2.01,survey"))
    assert not integrity.main(*args)
    assert "2 mm" in u1.qualify(*args)["warnings"][0]


def test_bracketing_and_integer_ns():
    times = np.array([EPOCH, EPOCH + 50_000_000])
    q = np.array([[0.] * 6, [1.] * 6])
    values = u1.interpolate(times, q, np.array([EPOCH, EPOCH + 1, EPOCH + 25_000_000, times[1]]))
    np.testing.assert_allclose(values[:, 0], [0, 2e-8, 0.5, 1])
    for t in (EPOCH - 1, times[-1] + 1):
        with pytest.raises(ValueError, match="unbracketed"):
            u1.interpolate(times, q, np.array([t]))
    times[-1] += 1
    with pytest.raises(ValueError, match="bracket"):
        u1.interpolate(times, q, np.array([EPOCH + 1]))


@pytest.mark.parametrize("edges", [u1.RANGES_M, u1.ANGLES_DEG])
def test_exact_bin_boundaries(edges):
    n = len(edges) - 1
    assert u1.bins(np.array(edges), edges).tolist() == list(range(n)) + [n-1]
    assert u1.bins(np.nextafter(edges, -np.inf), edges).tolist() == list(range(-1, n))
    assert u1.bins(np.nextafter(edges, np.inf), edges).tolist() == list(range(n+1))


def test_strict_plane_limits():
    assert u1.within_limits(u1.residuals(np.array([-4.999, 4.999, 4.999, -10., 10.])))
    assert not u1.within_limits(u1.residuals(np.array([5., -5.])))
    assert not u1.within_limits(u1.residuals(np.array([0., 0., 0., 10.001, -10.001])))


@pytest.mark.parametrize("columns,scans,eligible", [(29, 3, 29), (30, 2, 0), (30, 3, 30)])
def test_duplicate_returns_are_not_independent(columns, scans, eligible):
    samples = np.zeros((columns, scans, 2), dtype=u1.SAMPLE)
    samples["column"][:, :, :, 0] = np.arange(columns)[:, None, None]
    samples["scan"][:] = np.arange(scans)[None, :, None]
    samples["line"][:] = [1, 3]
    score = u1.score_window("plate", np.repeat(samples.flatten(), 4), (None, None))
    comparison = score["line_comparison"]
    assert comparison["columns"] == eligible
    assert comparison["pairs"] == eligible * scans
    assert score["verdict"] == ("PASS" if eligible == 30 else "NOT_EVALUATED")


def test_disjoint_envelope_does_not_fill_holes(tmp_path):
    args = session(tmp_path, "disjoint")
    assert not integrity.main(*args)
    report = u1.qualify(*args)
    assert report["qualified_envelope"] == [
        dict(range_m=[0.6, 0.9], incidence_deg=[30, 60]),
        dict(range_m=[1.2, 1.5], incidence_deg=[60, 90]),
    ]
    assert all(cell["verdict"] == "NOT_EVALUATED" for cell in report["cells"][9:12])


def test_tilted_fixture_signed_distance_and_projected_margins(tmp_path):
    c, s = math.cos(0.3), math.sin(0.3)
    normal = np.array([s, 0, c])
    rotation = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    centre = np.array([130., -870., 635.])
    rows = [(HERE / "truth.csv").read_text().splitlines()[0]]
    for name, width, height in (("plate", 200, 0), ("step", 100, 25)):
        corners = np.array([[-width, -width, height], [-width, width, height],
                            [width, width, height], [width, -width, height]])
        coords = (corners @ rotation.T + centre).ravel()
        rows.append(f"{name}," + ",".join(map(str, coords)) + ",1,probe")
    (tmp_path / "truth.csv").write_text("\n".join(rows))
    plate, step = integrity.load_truth(tmp_path)
    np.testing.assert_allclose(plate.normal, normal, atol=1e-10)
    np.testing.assert_allclose(plate.height(step.corners), 25)
    assert step.height(centre + normal * 20) == pytest.approx(-5)
    assert step.margins(centre, normal).min() == pytest.approx(100)


def test_noncommuting_fk_and_rotation_only_rays():
    # Two orthogonal revolute joints with translations between them and
    # a rotated mount. Verify two poses against hand-composed coordinates.
    y, z = np.array([0., 1., 0.]), np.array([0., 0., 1.])
    upper, lower = np.eye(4), np.eye(4)
    upper[:3, 3], lower[:3, 3] = [1., 0., 0.], [0., 1., 0.]
    mount = np.eye(4)
    mount[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    mount[:3, 3] = [0., 0., 1.]
    chain = [(upper, z), (lower, y)] + [(np.eye(4), z)] * 4
    q = np.zeros((2, 6))
    q[1, :2] = np.pi / 2
    points, rays = u1.project((chain, mount), q, np.array([[0., -1., 0.]] * 2))
    np.testing.assert_allclose(points, [[2000, 1000, 1000], [0, 1000, -1000]], atol=1e-10)
    np.testing.assert_allclose(rays, [[1, 0, 0], [0, 0, -1]], atol=1e-10)


def test_window_specific_ptp_failure_cannot_hide_in_run_percentile(tmp_path):
    args = session(tmp_path)
    path = args[0] / "ptp.csv"
    path.write_text(path.read_text().replace(",1,123,", ",1,1500000,", 1))
    assert integrity.check_ptp(args[0], EPOCH, END)[1] == 123
    assert integrity.main(*args)
    assert "offset" in u1.qualify(*args)["errors"][0]


def test_ptp_limits_survive_replay(tmp_path):
    args = session(tmp_path)
    path = args[0] / "ptp.csv"
    path.write_text(path.read_text().replace(",1,123,", ",1,1200000,"))
    assert not integrity.main(*args, p95_ms=1.25, max_ms=1.5)
    report = u1.qualify(*args)
    assert report["verdict"] == "PASS"
    assert report["criteria"]["ptp_limits_ms"] == dict(p95_ms=1.25, max_ms=1.5)


@pytest.mark.parametrize("defect", ["unlisted", "count", "type", "duplicate"])
def test_recording_inventory(tmp_path, defect):
    args = session(tmp_path)
    path = args[1] / "metadata.yaml"
    metadata = yaml.safe_load(path.read_text())
    topics = metadata["rosbag2_bagfile_information"]["topics_with_message_count"]
    if defect == "unlisted":
        (args[1] / "extra.mcap").write_bytes(b"")
    elif defect == "count":
        topics[0]["message_count"] += 1
    elif defect == "type":
        topics[0]["topic_metadata"]["type"] = "std_msgs/msg/Bool"
    else:
        topics.append(topics[0])
    path.write_text(yaml.safe_dump(metadata))
    assert integrity.main(*args)
    assert u1.qualify(*args)["verdict"] == "FAIL"
