"""Optional detector boundary events, keyed by the original acquisition."""

import json
import time

import rclpy
from std_msgs.msg import String

from luggage_perception.ros_message_adapters import stamp_key_ns


class PlaneTrace:
    def __init__(self, node, qos):
        self.node = node
        self.pub = node.create_publisher(String, "~/plane_trace", qos)

    def __call__(self, event, yolo, reason="", *, inputs=None):
        try:
            stamp = yolo.header.stamp
            payload = dict(stamp_ns=stamp_key_ns(stamp), event=event,
                           frame_id=self.node._world_frame, generation=yolo.generation,
                           yolo_optical_frame=yolo.header.frame_id,
                           instance_id=yolo.instance_id, reason=reason,
                           mono_ns=time.monotonic_ns())
            self.pub.publish(String(data=json.dumps(payload)))
            if event != "joined":
                return
            # Probe readiness at admission, including frames later coalesced.
            node = self.node
            depth, mask, intr = inputs.depth, inputs.mask, inputs.intrinsics
            if depth is None or mask is None or intr is None:
                self("incomplete", yolo, "missing depth, mask or intrinsics")
            elif node._tf_buffer.can_transform(
                    node._world_frame, depth.header.frame_id,
                    rclpy.time.Time.from_msg(stamp)):
                self("tf_ready", yolo)
            else:
                self("no_tf", yolo)
        except Exception as exc:
            self.node._warn_throttled("plane trace failed: %s" % exc)
