"""Publish one calibrated optical exposure from an acknowledged solver state."""
from array import array
from hashlib import sha256
import json
import time

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from luggage_sim_runtime.depth_image_adapter import convert_depth_metres_to_mm

HEIGHT, WIDTH = 360, 640
FRAME = "camera_depth_optical_frame"


def exposure(t_ns, dt_ns):
    return t_ns * 15 // 10**9 > (t_ns - dt_ns) * 15 // 10**9


def images(stamp, rgb, metres, k):
    if rgb.dtype != np.uint8 or rgb.shape != (HEIGHT, WIDTH, 3):
        raise ValueError("expected 640x360 rgb8")
    if metres.dtype != np.dtype("<f4") or metres.shape != (HEIGHT, WIDTH):
        raise ValueError("expected 640x360 32FC1 depth")
    k = np.asarray(k, dtype=float)
    if (k.shape != (3, 3) or not np.isfinite(k).all() or not np.array_equal(k[2], [0, 0, 1])
            or k[0, 0] <= 0 or k[1, 1] <= 0 or not 0 <= k[0, 2] < WIDTH or not 0 <= k[1, 2] < HEIGHT):
        raise ValueError("invalid calibration")
    header = Header(frame_id=FRAME)
    header.stamp.sec, header.stamp.nanosec = divmod(stamp, 10**9)
    info = CameraInfo(header=header, width=WIDTH, height=HEIGHT, distortion_model="plumb_bob",
                      d=[0.] * 5, k=k.ravel().tolist(), r=np.eye(3).ravel().tolist(),
                      p=np.column_stack((k, np.zeros(3))).ravel().tolist())
    raw = metres.tobytes()
    mm, error = convert_depth_metres_to_mm("32FC1", WIDTH, HEIGHT, WIDTH * 4, raw)
    if error:
        raise ValueError(error)

    def image(encoding, size, data):
        return Image(header=header, width=WIDTH, height=HEIGHT, encoding=encoding,
                     is_bigendian=0, step=WIDTH * size, data=array("B", data))

    return info, image("rgb8", 3, rgb.tobytes()), image("32FC1", 4, raw), image("16UC1", 2, mm)


class Camera:
    def __init__(self, node, scene, output):
        self.scene = scene
        self.color = node.create_publisher(Image, "/camera/color/image_raw", 5)
        self.metres = node.create_publisher(Image, "/camera/depth/image_meters", 5)
        self.depth = node.create_publisher(Image, "/camera/depth/image_raw", 5)
        self.infos = [node.create_publisher(CameraInfo, f"/camera/{stream}/camera_info", QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                      for stream in ("color", "depth")]
        self.trace = (output / "camera.jsonl").open("x", buffering=1)
        self.count = 0

    def step(self, state):
        stamp = state["sim_ns"]
        if not exposure(stamp, state["dt_ns"]):
            return
        start = time.monotonic_ns()
        rgb, depth, k = self.scene.camera(state)
        rendered = time.monotonic_ns()
        info, color, metres, aligned = images(stamp, rgb, depth, k)
        for publisher in self.infos:
            publisher.publish(info)
        self.color.publish(color)
        self.metres.publish(metres)
        self.depth.publish(aligned)
        self.count += 1
        row = dict(epoch=state["epoch"], frame_seq=self.count, seq=state["seq"], exposure_ns=stamp,
                   arrival=state["arrival"], render_ns=rendered-start, published_ns=time.monotonic_ns(),
                   frame_id=FRAME, k=info.k.tolist(), rgb_sha256=sha256(color.data).hexdigest(),
                   depth_sha256=sha256(aligned.data).hexdigest(),
                   image_bytes=sum(len(m.data) for m in (color, metres, aligned)))
        self.trace.write(json.dumps(row, allow_nan=False) + "\n")

    def close(self):
        self.trace.close()
