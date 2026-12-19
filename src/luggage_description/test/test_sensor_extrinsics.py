"""Offline E02 acceptance. Set BAG, EVID and OUT to exercise real MCAP inputs."""

import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.runtime_profile import canonical_hash
from luggage_description.sensor_extrinsics import (
    CAMERA, LIDAR, EOF, coarse_preview, load_profile, recorded_profile, save_profile,
)


def model(kind="fixed"):
    return "<robot>" + "".join(
        f'<joint type="{kind}"><parent link="{EOF}"/><child link="{link}"/>'
        '<origin xyz="0 .2 0" rpy=".1 0 .5"/></joint>'
        for link in ("camera_link", LIDAR)) + "</robot>"


@pytest.fixture
def base():
    return recorded_profile(model(), np.eye(4), "a" * 64, np.eye(3).ravel())


@pytest.mark.parametrize("path,value", [
    ("schema", "v2"), ("parent_frame", "suction_contact_frame"),
    ("scope", "fine_reviewed"), ("direction", "sensor_from_parent"),
    ("camera.sensor_id", "other"), ("lidar.frame_id", CAMERA),
    ("camera.xyz_m", [10, 10, 10]), ("camera.quaternion_xyzw", [0, 0, 0, 1.000002]),
    ("depth_model.unit", "m"), ("depth_model.gain", -1),
    ("source_sha256", "0" * 64), ("validity.model_sha256", "0" * 64),
    ("camera.delta", [1, 0, 0]), ("camera.source", None),
])
def test_reject_even_if_rehashed(tmp_path, base, path, value):
    file = tmp_path / "profile.yaml"
    save_profile(base, file)
    doc = json.loads(file.read_text())
    section, _, key = path.rpartition(".")
    (doc[section] if section else doc)[key] = value
    del doc["profile_sha256"], doc["profile_id"]
    doc["profile_id"] = doc["scope"] + "/" + canonical_hash(doc)
    doc["profile_sha256"] = canonical_hash(doc)
    file.write_text(json.dumps(doc))
    with pytest.raises(ValueError):
        load_profile(file, source_sha256=base.source_sha256)


def test_fail_closed(base, tmp_path):
    file = tmp_path / "profile.yaml"
    save_profile(base, file)
    with pytest.raises(ValueError):
        load_profile(file, source_sha256="b" * 64)
    for content in ["{", file.read_text().replace("recorded", "modified"),
                    file.read_text().replace('"gain": 1.0', '"gain": NaN')]:
        file.write_text(content)
        with pytest.raises(ValueError):
            load_profile(file, source_sha256=base.source_sha256)
    for xml, optical in [(model(), None), (model("revolute"), np.eye(4)),
                         (model(), np.diag([-1, 1, 1, 1]))]:
        with pytest.raises(ValueError):
            recorded_profile(xml, optical, "a" * 64, np.eye(3).ravel())
    preview = coarse_preview(base, np.eye(3), np.zeros(3))
    with pytest.raises(ValueError):
        coarse_preview(preview, np.eye(3), np.zeros(3))
    with pytest.raises(ValueError):
        base.project("camera", np.ones((1, 3)), np.eye(4), frame_id=EOF)


@pytest.mark.parametrize("sensor,frame,other", [
    ("camera", CAMERA, "lidar"), ("lidar", LIDAR, "camera"),
])
@pytest.mark.parametrize("mm,degrees", [(10, 0), (0, 1)])
def test_local_isolation(base, sensor, frame, other, mm, degrees):
    angle = np.deg2rad(degrees)
    rot = Rotation.from_euler("z", angle).as_matrix()
    translation = [mm / 1000, 0, 0]
    if sensor == "camera":
        changed = coarse_preview(base, rot, translation)
    else:
        # Insert a local offset after the original seat, keeping the optical path.
        xml = model().replace(LIDAR, "seat").replace(
            "</robot>", f'<joint type="fixed"><parent link="seat"/><child link="{LIDAR}"/>'
            f'<origin xyz="{mm / 1000} 0 0" rpy="0 0 {angle}"/></joint></robot>')
        changed = recorded_profile(xml, np.eye(4), "a" * 64, np.eye(3))
    mount = base.transform(sensor)
    tcp = np.eye(4)
    tcp[:3, 3] = [.1, -.2, .3]
    tcp[:3, :3] = Rotation.from_euler("y", .8).as_matrix()
    previous = tcp.copy()
    expected = tcp @ mount @ [np.cos(angle) + mm/1000, np.sin(angle), .5, 1]
    projected = changed.project(sensor, [[1, 0, .5]], tcp, frame_id=frame)
    np.testing.assert_allclose(projected[0], expected[:3], atol=1e-12)
    np.testing.assert_array_equal(changed.transform(other), base.transform(other))
    np.testing.assert_array_equal(tcp, previous)


def test_gain_and_snapshot(tmp_path, base):
    file = tmp_path / "profile.yaml"
    preview = coarse_preview(base, np.eye(3), np.zeros(3), .98)
    save_profile(preview, file)
    loaded = load_profile(file, source_sha256=base.source_sha256)
    file.unlink()
    with pytest.raises(FileNotFoundError):
        load_profile(file, source_sha256=base.source_sha256)
    for sensor, frame, z in [("camera", CAMERA, .98), ("lidar", LIDAR, 1)]:
        expected = base.transform(sensor) @ [0, 0, z, 1]
        points = loaded.project(sensor, [[0, 0, 1]], np.eye(4), frame_id=frame)
        np.testing.assert_allclose(points[0], expected[:3])


def _read_recording(bag):
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_py import BufferCore

    aligned = "/camera/d555/aligned_depth_to_color/"
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(bag), storage_id="mcap"), rb.ConverterOptions("", ""))
    reader.set_filter(rb.StorageFilter(topics=[
        "/tf_static", "/robot_description", "/livox/lidar",
        aligned+"image_raw", aligned+"camera_info"]))
    tf = BufferCore()
    models, images, infos = [], {}, {}
    cloud = None
    stamp = None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == "/tf_static":
            for tr in deserialize_message(data, TFMessage).transforms:
                tf.set_transform_static(tr, "bag")
        elif topic == "/robot_description":
            models.append(deserialize_message(data, String).data)
        elif topic == "/livox/lidar":
            if cloud is None:
                cloud = deserialize_message(data, PointCloud2)
        elif stamp is None:
            is_image = topic.endswith("image_raw")
            msg = deserialize_message(data, Image if is_image else CameraInfo)
            key = Time.from_msg(msg.header.stamp).nanoseconds
            (images if is_image else infos)[key] = msg
            if key in images and key in infos:
                stamp = key

    def static(parent, frame):
        tr = tf.lookup_transform_core(parent, frame, Time()).transform
        p, q = tr.translation, tr.rotation
        a = np.eye(4)
        a[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        a[:3, 3] = [p.x, p.y, p.z]
        return a

    xml, = models
    depth, info = images[stamp], infos[stamp]
    assert depth.header.frame_id == info.header.frame_id == CAMERA
    assert depth.encoding == "16UC1" and not depth.is_bigendian
    assert depth.step == depth.width*2 and cloud.header.frame_id == LIDAR
    z = np.frombuffer(depth.data, "<u2").reshape(depth.height, depth.width)
    v, u = np.nonzero(z)
    k = info.k
    rays = np.column_stack(((u-k[2])/k[0], (v-k[5])/k[4], np.ones(len(u))))
    xyz = read_points(cloud, field_names=["x", "y", "z"])
    lidar = np.column_stack([xyz[field] for field in "xyz"]).astype(float)
    valid = np.isfinite(lidar).all(axis=1) & (lidar != 0).any(axis=1)
    points = {"camera": rays * (z[v, u, None]*.001), "lidar": lidar[valid]}
    stamps = {"camera": stamp, "lidar": Time.from_msg(cloud.header.stamp).nanoseconds}
    return xml, static, k, points, stamps


@pytest.mark.skipif(not os.getenv("BAG"), reason="offline MCAP fixture requires BAG")
def test_recording(tmp_path):
    bag = Path(os.environ["BAG"])
    evidence = Path(os.environ["EVID"])
    out = Path(os.environ["OUT"]) / "E02"
    out.mkdir(parents=True, exist_ok=True)
    snapshot = json.loads((evidence / "g10-eof-coarse-g2/recorded.json").read_text())
    assert snapshot["parent"] == EOF and snapshot["direction"] == "parent_from_sensor"
    expected = (evidence / "g10-pink-calibration-20261215/source.sha256").read_text().split()[0]
    mcap, = bag.glob("*.mcap")
    digest = hashlib.sha256()
    with mcap.open("rb") as stream:
        while chunk := stream.read(2**20):
            digest.update(chunk)
    assert digest.hexdigest() == expected
    xml, static, k, points, stamps = _read_recording(bag)
    base = recorded_profile(xml, static("camera_link", CAMERA), expected, k)
    file = tmp_path / "recorded.yaml"
    save_profile(base, file)
    save_profile(base, out / "recorded.yaml")
    timings = []
    for _ in range(100):
        start = time.perf_counter_ns()
        loaded = load_profile(file, source_sha256=base.source_sha256)
        timings.append((time.perf_counter_ns()-start)/1e6)
    file.unlink()
    with pytest.raises(FileNotFoundError):
        load_profile(file, source_sha256=base.source_sha256)
    result = dict(load_ms=timings, p95_ms=np.percentile(timings, 95),
                  profile_sha256=loaded.profile_sha256)
    for sensor, frame in [("camera", CAMERA), ("lidar", LIDAR)]:
        ref = static(EOF, frame)
        original = snapshot["poses"][frame]
        np.testing.assert_allclose(ref[:3, 3], original["xyz_m"], atol=1e-12)
        rotation = Rotation.from_quat(original["quaternion_xyzw"])
        np.testing.assert_allclose(ref[:3, :3], rotation.as_matrix(), atol=1e-12)
        diff = np.linalg.inv(ref) @ loaded.transform(sensor)
        p = points[sensor]
        actual = loaded.project(sensor, p, np.eye(4), frame_id=frame)
        error = actual - (p @ ref[:3, :3].T + ref[:3, 3])
        result[sensor] = dict(stamp_ns=stamps[sensor], count=len(p),
                              translation_mm=np.linalg.norm(diff[:3, 3])*1000,
                              angle_deg=np.rad2deg(Rotation.from_matrix(diff[:3, :3]).magnitude()),
                              max_mm=np.linalg.norm(error, axis=1).max()*1000)
    (out / "roundtrip.json").write_text(json.dumps(result, indent=2))
    for sensor in ["camera", "lidar"]:
        record = result[sensor]
        assert record["count"] > 0 and record["max_mm"] <= .01
        assert record["translation_mm"] <= .01 and record["angle_deg"] <= .001
    assert result["p95_ms"] <= 20
