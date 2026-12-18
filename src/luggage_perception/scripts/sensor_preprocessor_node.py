#!/usr/bin/env python3
"""Thin ROS 2 node around SensorPreprocessor (depth-primary, PF-R9 g2).

Subscribes the canonical colour-aligned RGBD set plus /joint_states, pairs
them by exact payload stamp, and republishes each product under its own
acquisition stamp (identical for an exactly co-stamped set). Raw Image input
retains payload identity; compressed hardware transport is decoded exactly
once at this boundary.
"""

from __future__ import division

# Cap BLAS/OpenMP worker threads BEFORE numpy (transitively) loads: any
# residual gemm in this process would otherwise fan out over every core
# and busy-spin (PF-R9 measured; the hot path avoids BLAS entirely — see
# sensor_preprocessor.transform_points).
import os as _os
for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS",
             "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    _os.environ.setdefault(_var, "1")

import collections as _collections
import threading
from luggage_perception.local_pickup import pickup_outputs
import json
from luggage_perception.allocator_maintenance import start_malloc_trim_timer as _start_malloc_trim_timer
import time as _time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from std_msgs.msg import String
import tf2_ros

from luggage_perception import ros_message_adapters as adapters
from luggage_perception.motion_stability_filter import MotionStabilityGate
from luggage_perception.sensor_preprocessor import SensorPreprocessor
from luggage_perception.frame_boundary_records import admit_sensor_observation
from luggage_description.frame_diagnostics import BoundaryContractError


class SensorPreprocessorNode(Node):

    input_evidence = None

    def __init__(self, local=None, **options):
        super().__init__("sensor_preprocessor", **options)
        self._declare_params()
        if bool(self.get_parameter("enable_lidar_output").value):
            raise RuntimeError(
                "enable_lidar_output is true, but per-point lidar deskew is "
                "not implemented; refusing to publish uncompensated geometry"
            )

        # CameraInfo provenance is declared, never inferred at runtime. A
        # backend that publishes one info (Gazebo rgbd_camera) must say so;
        # otherwise both products need their own topic and a missing slot
        # fails closed instead of borrowing the other product's pinhole.
        color_info_topic = str(
            self.get_parameter("input.color_camera_info").value).strip()
        self._camera_info_shared = bool(
            self.get_parameter("camera_info_shared").value)
        if color_info_topic and self._camera_info_shared:
            raise RuntimeError(
                "camera_info_shared is true but input.color_camera_info is "
                "set: declare one shared info input or two real ones")
        if not color_info_topic and not self._camera_info_shared:
            raise RuntimeError(
                "no input.color_camera_info and camera_info_shared is false: "
                "the colour CameraInfo slot would never fill")

        joint_names = list(
            self.get_parameter("motion_gate.joint_names").value or []
        )
        self._core = SensorPreprocessor(
            camera_maxlen=int(self.get_parameter("camera_maxlen").value),
            camera_horizon_sec=float(
                self.get_parameter("camera_horizon_sec").value),
            camera_slop_sec=float(self.get_parameter("camera_slop_sec").value),
            camera_pair_tolerance_sec=float(
                self.get_parameter("camera_pair_tolerance_sec").value),
            camera_wait_deadline_sec=float(
                self.get_parameter("camera_wait_deadline_sec").value),
            camera_info_max_age_sec=float(
                self.get_parameter("camera_info_max_age_sec").value),
            camera_info_shared=self._camera_info_shared,
            camera_geometry_max_depth_dt_sec=float(
                self.get_parameter(
                    "camera_geometry_max_depth_dt_sec").value),
            joint_horizon_sec=float(
                self.get_parameter("joint_horizon_sec").value),
            output_cloud_frame=str(
                self.get_parameter("output_cloud_frame").value),
            stale_sec=float(self.get_parameter("stale_sec").value),
            motion_gate=MotionStabilityGate(
                joint_names=joint_names,
                velocity_threshold=float(
                    self.get_parameter("motion_gate.velocity_threshold").value),
                settle_time_sec=float(
                    self.get_parameter("motion_gate.settle_time_sec").value),
                joint_state_timeout_sec=float(
                    self.get_parameter(
                        "motion_gate.joint_state_timeout_sec").value),
                enabled=bool(self.get_parameter("motion_gate.enabled").value),
            ),
            joint_names=joint_names,
        )

        self._cb_counts = {
            "rgb": 0, "depth": 0, "info": 0, "joints": 0,
        }
        self._use_compressed = bool(
            self.get_parameter("input.use_compressed").value)
        # PF-R9 g2: complete-path stage timing (D1 instrument, retained as
        # diagnostics): receive->view, core, emit-queue wait, output
        # construction, per-product publish.
        self._d1 = _collections.defaultdict(
            lambda: _collections.deque(maxlen=256))
        self._d1_bytes = _collections.Counter()
        # Bounded emit queue; the daemon publisher thread in main() drains
        # it so a slow large-message publish never head-of-line-blocks the
        # sensor callbacks.
        self._emit_queue = _collections.deque(maxlen=4)
        self._emit_drops = 0
        self._seen_epoch = 0

        reliability_name = str(
            self.get_parameter("camera_input_qos_reliability").value
        ).strip().lower()
        if reliability_name not in ("reliable", "best_effort"):
            raise ValueError(
                "camera_input_qos_reliability must be reliable or best_effort")
        input_qos = QoSProfile(
            depth=5,
            reliability=(ReliabilityPolicy.BEST_EFFORT
                         if reliability_name == "best_effort"
                         else ReliabilityPolicy.RELIABLE),
            history=HistoryPolicy.KEEP_LAST,
        )
        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        joint_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        output = pickup_outputs(self, local)
        color_qos = (QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
                     if self.get_parameter("reliable_color_output").value else sensor_qos)
        self._pub_color = output(
            Image, self.get_parameter("output.color_image").value, color_qos)
        self._pub_color_info = output(
            CameraInfo, self.get_parameter("output.color_info").value, sensor_qos)
        # Aligned depth is the mandatory geometry input: publish RELIABLE
        # so exact-stamp consumers (detector) never lose a frame. BEST_
        # EFFORT subscribers stay compatible.
        depth_pub_qos = QoSProfile(
            depth=15, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)
        self._pub_depth = output(
            Image, self.get_parameter("output.depth_image").value,
            depth_pub_qos)
        self._pub_depth_info = output(
            CameraInfo, self.get_parameter("output.depth_info").value, sensor_qos)
        self._pub_status = self.create_publisher(
            String, self.get_parameter("output.status").value, status_qos)

        image_type = CompressedImage if self._use_compressed else Image
        self.create_subscription(
            image_type, self.get_parameter("input.color_image").value,
            self._on_color, input_qos)
        self.create_subscription(
            image_type, self.get_parameter("input.depth_image").value,
            self._on_depth, input_qos)
        self.create_subscription(
            CameraInfo, self.get_parameter("input.camera_info").value,
            self._on_camera_info, input_qos)
        if color_info_topic:
            self.create_subscription(
                CameraInfo, color_info_topic, self._on_color_info, input_qos)
        self.create_subscription(
            JointState, self.get_parameter("input.joint_states").value,
            self._on_joints, joint_qos)

        self.get_logger().info(
            "sensor_preprocessor ready (depth-primary): frame=%s "
            "pair_tolerance=%.3fs wait_deadline=%.3fs maxlen=%d/%.1fs "
            "compressed=%s input_qos=%s camera_info_shared=%s"
            % (self.get_parameter("output_cloud_frame").value,
               self._core.camera_pair_tolerance_sec,
               self._core.camera_wait_deadline_sec,
               int(self.get_parameter("camera_maxlen").value),
               float(self.get_parameter("camera_horizon_sec").value),
               self._use_compressed, reliability_name,
               self._camera_info_shared)
        )
        if self._camera_info_shared:
            self.get_logger().warning(
                "camera_info_shared: %s describes both colour and aligned "
                "depth; observations are flagged info_aliased"
                % self.get_parameter("input.camera_info").value)
        if self._core.camera_pair_tolerance_sec > 0.0:
            self.get_logger().warning(
                "camera_pair_tolerance_sec=%.3fs: a colour/depth pair that is "
                "not exactly co-stamped is emitted with paired_exact=false; "
                "geometry_ok still requires depth_dt<=%.3fs and the motion gate"
                % (self._core.camera_pair_tolerance_sec,
                   self._core.camera_geometry_max_depth_dt_sec))

    def _declare_params(self):
        defaults = {
            "input.color_image": "/camera/color/image_raw",
            "input.depth_image": "/camera/depth/image_raw",
            "input.camera_info": "/camera/depth/camera_info",
            "input.color_camera_info": "",
            "input.joint_states": "/joint_states",
            "input.use_compressed": False,
            "output.color_image": "/luggage/preprocessed/camera/color/image",
            "output.color_info": "/luggage/preprocessed/camera/color/camera_info",
            "output.depth_image": "/luggage/preprocessed/camera/depth/image",
            "output.depth_info": "/luggage/preprocessed/camera/depth/camera_info",
            "output.status": "/luggage/preprocessed/status",
            "output_cloud_frame": "camera_depth_optical_frame",
            "enable_lidar_output": False,
            "enable_imu": False,
            # PF-R9 g2 split: pairing tolerance (~exact; aligned streams
            # are co-stamped) and wait deadline (canonical camera clock,
            # never advanced by /joint_states).
            "camera_slop_sec": 0.005,
            "camera_pair_tolerance_sec": 0.005,
            "camera_wait_deadline_sec": 0.060,
            "camera_info_max_age_sec": 1.0,
            # Declared, not inferred: true only for a backend that
            # publishes one CameraInfo for both products.
            "camera_info_shared": False,
            # geometry_ok may be true for a non-exact pair when the motion
            # gate accepts and |depth-rgb| is at most this (0.0 = exact only).
            "camera_geometry_max_depth_dt_sec": 0.005,
            "camera_input_qos_reliability": "reliable",
            "reliable_color_output": False,
            # PF-R9 g2 fixed camera cache contract.
            "camera_maxlen": 15,
            "camera_horizon_sec": 1.0,
            "joint_horizon_sec": 1.0,
            "stale_sec": 0.15,
            "motion_gate.joint_names": [
                "elfin_joint1", "elfin_joint2", "elfin_joint3",
                "elfin_joint4", "elfin_joint5", "elfin_joint6",
            ],
            "motion_gate.velocity_threshold": 0.02,
            "motion_gate.settle_time_sec": 0.5,
            "motion_gate.joint_state_timeout_sec": 1.0,
            "motion_gate.enabled": False,
            # ST03 F02: observation boundary admission is enabled only by an
            # explicit scene revision; without one, product behaviour is
            # byte-identical to the pre-ST03 node.
            "frame_scene_revision": "",
            "frame_request_prefix": "observe",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self._frame_scene_revision = str(
            self.get_parameter("frame_scene_revision").value or "")
        self._frame_request_id = "%s-boot" % str(
            self.get_parameter("frame_request_prefix").value or "observe")

    def _observation_context(self, frame_id=""):
        from luggage_description.frame_diagnostics import BoundaryContext
        return BoundaryContext(
            "F02", "sensor_preprocessor_node", "downstream_observation_join",
            self._frame_request_id, self._frame_scene_revision,
            str(frame_id), "", "acquisition")

    # ------------------------------------------------------------------
    # Sensor callbacks (payload-owning, no materialisation)
    # ------------------------------------------------------------------

    def _d1_note(self, label, dt_sec):
        self._d1[label].append(dt_sec * 1000.0)

    def _on_color(self, msg):
        if self.input_evidence is not None:
            self.input_evidence("input_rgb", msg)
        t0 = _time.monotonic()
        self._cb_counts["rgb"] += 1
        if self._use_compressed:
            self._d1_bytes["compressed_color_input"] += len(msg.data)
            frame = adapters.rgb_frame_from_compressed_msg(msg)
            layout = "format %s" % getattr(msg, "format", "")
        else:
            frame = adapters.rgb_frame_from_msg(msg)
            layout = "encoding %s" % getattr(msg, "encoding", "")
        t1 = _time.monotonic()
        self._d1_note("rgb_view_ms", t1 - t0)
        if frame is None:
            self._warn_throttled(
                "dropping colour image with unsupported/truncated layout "
                "(%s)" % layout)
            return
        observation = self._core.update_rgb(frame)
        t2 = _time.monotonic()
        self._d1_note("rgb_core_ms", t2 - t1)
        self._handle(observation)

    def _on_depth(self, msg):
        if self.input_evidence is not None:
            self.input_evidence("input_depth", msg)
        t0 = _time.monotonic()
        self._cb_counts["depth"] += 1
        if self._use_compressed:
            self._d1_bytes["compressed_depth_input"] += len(msg.data)
            frame = adapters.depth_frame_from_compressed_msg(msg)
            layout = "format %s" % getattr(msg, "format", "")
        else:
            frame = adapters.depth_frame_from_msg(msg)
            layout = "encoding %s" % getattr(msg, "encoding", "")
        t1 = _time.monotonic()
        self._d1_note("depth_view_ms", t1 - t0)
        if frame is None:
            self._warn_throttled(
                "dropping depth image with unsupported/truncated layout "
                "(%s)" % layout)
            return
        observation = self._core.update_depth(frame)
        t2 = _time.monotonic()
        self._d1_note("depth_core_ms", t2 - t1)
        self._handle(observation)

    def _on_camera_info(self, msg):
        self._cb_counts["info"] += 1
        frame = adapters.camera_info_frame_from_msg(msg)
        if frame is None:
            return
        # This topic owns the aligned-depth slot only. With
        # camera_info_shared the core aliases it into the colour slot and
        # marks the observation, instead of the node silently writing both.
        self._handle(self._core.update_camera_info(frame, slots=("depth",)))

    def _on_color_info(self, msg):
        frame = adapters.camera_info_frame_from_msg(msg)
        if frame is None:
            return
        self._handle(self._core.update_camera_info(frame, slots=("color",)))

    def _on_joints(self, msg):
        self._cb_counts["joints"] += 1
        sample = adapters.joint_sample_from_msg(
            msg, fallback_stamp_sec=self.get_clock().now().nanoseconds * 1e-9)
        if sample is None:
            return
        self._handle(self._core.update_joint_state(sample))

    def _warn_throttled(self, message, period_sec=2.0):
        now = self.get_clock().now().nanoseconds * 1e-9
        last = getattr(self, "_warn_stamp", 0.0)
        if now - last <= period_sec:
            return
        self._warn_stamp = now
        self.get_logger().warning(message)

    # ------------------------------------------------------------------
    # Emit queue (publisher thread drains it; see main)
    # ------------------------------------------------------------------

    def _handle(self, observation):
        if self._core.camera_epoch != self._seen_epoch:
            # Rollback epoch: drop every pending pre-rollback output.
            self._emit_queue.clear()
            self._seen_epoch = self._core.camera_epoch
        if observation is None:
            return
        if len(self._emit_queue) >= self._emit_queue.maxlen:
            self._emit_drops += 1
        self._emit_queue.append((_time.monotonic(), observation))

    def _publish_observation(self, obs):
        """Identity republish: payloads shared, each product keeps its stamp.

        An accepted acquisition is exactly co-stamped, so colour and depth
        both carry ``primary_stamp``. A tolerance pair keeps the two source
        stamps, which is why a downstream exact-stamp join simply never
        matches it: two exposures must not look like one.

        ST03 F02: every product is admitted at the boundary — truthful
        frame, explicit own acquisition stamp — before any publish; a
        rejected product is dropped with a throttled diagnostic, never
        re-stamped with ``now()`` or published anyway.
        """
        color_stamp = adapters.acquisition_stamp(obs.stamp_key, obs.rgb_stamp)
        depth_stamp = adapters.acquisition_stamp(obs.depth_stamp_key, obs.depth_stamp)
        b0 = _time.monotonic()
        msgs = []
        if obs.rgb is not None and obs.flags.rgb_ok:
            out = adapters.image_msg_from_frame(obs.rgb, color_stamp)
            self._d1_bytes["color"] += len(out.data)
            msgs.append((self._pub_color, out, "color"))
        # Publish-on-demand stays as idle/debug hygiene only (no D3
        # credit): in the accepted graph colour and depth both have
        # subscribers.
        if (obs.depth is not None and obs.flags.depth_ok
                and self._pub_depth.get_subscription_count() > 0):
            out = adapters.depth_msg_from_frame(obs.depth, depth_stamp)
            self._d1_bytes["depth"] += len(out.data)
            msgs.append((self._pub_depth, out, "depth"))
        # Each CameraInfo is dated by the image it describes, so a
        # single-input consumer's age check stays meaningful.
        if obs.color_info is not None and obs.flags.color_info_ok:
            msgs.append((self._pub_color_info,
                         adapters.camera_info_msg_from_frame(
                             obs.color_info, color_stamp), "info"))
        if obs.depth_info is not None and obs.flags.depth_info_ok:
            msgs.append((self._pub_depth_info,
                         adapters.camera_info_msg_from_frame(
                             obs.depth_info, depth_stamp), "info"))
        b1 = _time.monotonic()
        self._d1_note("build_total_ms", b1 - b0)
        admitted = msgs
        if self._frame_scene_revision:
            admitted = []
            for pub, msg, kind in msgs:
                record = {
                    "contract_version": 2,
                    "frame_id": str(msg.header.frame_id),
                    "length_unit": "m",
                    "stamp_ns": int(msg.header.stamp.sec) * 1_000_000_000
                    + int(msg.header.stamp.nanosec),
                    "time_basis": "acquisition",
                    "scene_revision": self._frame_scene_revision,
                    "request_id": self._frame_request_id,
                }
                try:
                    admit_sensor_observation(
                        record, self._observation_context())
                except BoundaryContractError as error:
                    self._warn_throttled(
                        "observation %s rejected at boundary (%s %s)"
                        % (kind, error.code, error.field))
                    self._cb_counts["boundary_rejects"] = (
                        self._cb_counts.get("boundary_rejects", 0) + 1)
                    continue
                admitted.append((pub, msg, kind))
        for pub, msg, kind in admitted:
            p0 = _time.monotonic()
            pub.publish(msg)
            p1 = _time.monotonic()
            self._d1_note("pub_%s_ms" % kind, p1 - p0)

    def _on_status_timer(self):
        payload = self._core.diagnostics()
        payload["callbacks"] = dict(self._cb_counts)
        payload["emit_queue_drops"] = self._emit_drops
        payload["emit_queue_depth"] = len(self._emit_queue)
        if self._d1:
            import numpy as _np
            d1 = {}
            for label, values in sorted(self._d1.items()):
                if values:
                    d1[label] = {
                        "n": len(values),
                        "p50": float(_np.percentile(values, 50)),
                        "p95": float(_np.percentile(values, 95)),
                        "max": float(max(values)),
                    }
            payload["d1_stage_ms"] = d1
            payload["d1_bytes_total"] = dict(self._d1_bytes)
        self._publish_status_payload(payload)

    def _publish_status(self, obs):
        payload = self._core.diagnostics(now=obs.primary_stamp, observation=obs)
        payload["callbacks"] = dict(self._cb_counts)
        payload["emit_queue_depth"] = len(self._emit_queue)
        self._publish_status_payload(payload)

    def _publish_status_payload(self, payload):
        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        self._pub_status.publish(msg)




def start_publisher(node):
    # Single-threaded spin + daemon publisher thread (PF-R9 measured form:
    # a MultiThreadedExecutor starved timers/services on this stack).
    stop = threading.Event()

    def publisher_loop():
        last_status = 0.0
        while not stop.is_set():
            try:
                enqueued_at, observation = node._emit_queue.popleft()
            except IndexError:
                _time.sleep(0.002)
                continue
            if observation.camera_epoch != node._core.camera_epoch:
                continue
            node._d1_note("queue_wait_ms", _time.monotonic() - enqueued_at)
            node._publish_observation(observation)
            node._publish_status(observation)
            now = _time.monotonic()
            if now - last_status >= 1.0:
                last_status = now
                try:
                    node._on_status_timer()
                except Exception:  # noqa: BLE001 diagnostics must not kill
                    pass

    thread = threading.Thread(target=publisher_loop, daemon=True)
    thread.start()
    return stop, thread


def main():
    rclpy.init()
    node = SensorPreprocessorNode()
    node._trim_stop = _start_malloc_trim_timer()
    stop, thread = start_publisher(node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        thread.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
