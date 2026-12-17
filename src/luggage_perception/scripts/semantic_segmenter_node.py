#!/usr/bin/env python3
"""RGB -> semantic label mask node (ROS 2 Humble port).

Thin node shell around ``SemanticSegmenter`` (see
docs/architecture/perception_architecture.md): subscribes the preprocessed
RGB stream, runs the segmenter, publishes the label mask.

The suction-panel silhouette is a fixed image-space mask (camera bolted to
the panel). The node builds it from the collision meshes plus the mount TF
(or the URDF chain in yaml) and live camera_info; the algorithm only paints
the boolean mask.

Subscribes the *preprocessed* color image so the mask inherits the RGB
``primary_stamp`` and the downstream point filter can join on exact stamps
with the preprocessed cloud.

The label mask and overlay stay BEST_EFFORT. ``instance_mask`` is
RELIABLE so the detector's exact-stamp subscription can connect; a
BEST_EFFORT subscriber (the point filter) still matches. A BEST_EFFORT
publisher is incompatible with that RELIABLE subscription, and the
detector then never receives the topic.
``/luggage/semantic/yolo_detections`` is the structured per-frame box
list (BEST_EFFORT, depth 10). ``~/stats_json`` is transient-local so a
late consumer sees the last record.
"""

from __future__ import division

import json
import os
import time

import numpy as np

import rclpy
from luggage_perception.local_pickup import pickup_inputs, pickup_outputs
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ament_index_python.packages import get_package_share_directory

from luggage_msgs.msg import YoloBox, YoloDetections
from luggage_perception import ros_message_adapters as adapters
from luggage_perception.cargo_instance_tracker import parse_current_box_payload
from luggage_perception.detection_frame_join import yolo_box_fields_from_detections
from luggage_perception.stamp_ring_buffer import CameraTimeline, NS
from luggage_perception.segmenter_ingest import SegmenterIngest
from luggage_perception.detect_overlay import (
    draw_timestamp_banner,
    timestamp_banner_lines,
)
from luggage_perception.semantic_segmenter import (
    LIVE_CONFIDENCE_PARAMS,
    normalize_rgb_image,
    WorkspaceAcceptanceContext,
    backend_matches_require,
    build_segmenter,
    confidence_floors,
    draw_detections_overlay,
    set_live_confidence_param,
)
from luggage_perception.wrist_self_body import (
    matrix_from_translation_quaternion,
    optical_from_panel_matrix,
    panel_mask_from_meshes,
)


class SemanticSegmenterNode(Node):

    def __init__(self, local=None):
        super().__init__("semantic_segmenter")
        defaults = {
            "backend": "stub",
            "pickup_mode": "continuous",
            "model_name": "yolov8s-world.pt",
            "device": "cuda",
            "confidence_threshold": 0.2,
            "robot_arm_confidence_threshold": 0.5,
            "cargo_min_confidence": 0.2,
            "sam2.checkpoint": "facebook/sam2-hiera-small",
            "sam2.model_type": "sam2_hiera_s",
            "prompts": [""],
            "class_mapping_labels": [-1],
            # Non-empty and not a prefix of stats["backend"] -> RuntimeError
            # at startup, so an eval never silently runs the stub fallback.
            "require_backend": "",
            "pickup_region_file": "",
            # 0 = unlimited. YOLO on CPU is slower than the 4-6 Hz input;
            # unlimited processing would pile callbacks up.
            "max_rate_hz": 0.0,
            "publish_overlay": True,
            # PF-R9 g2: stats serialization on a timer (0 keeps per-frame
            # for unit tests) — the per-frame json.dumps was a measured
            # mask-rate limiter.
            "stats_publish_hz": 1.0,
            "temporal_window_frames": 5,
            "temporal_min_positive_ratio": 0.5,
            "temporal_scene_change_mad": 10.0,
            "temporal_bbox_iou_reset": 0.3,
            "self_body_row_start_frac": 0.0,
            "self_body_from_mesh": False,
            "self_body_dilate_px": 0,
            "self_body_mesh_package": "luggage_gazebo",
            "self_body_mesh_dir": "models/suction_panel/collision",
            "self_body_meshes": [""],
            "self_body_mesh_origin": [0.0, 0.0, 0.0],
            "self_body_camera_frame": "camera_depth_optical_frame",
            "self_body_panel_frame": "suction_panel",
            "self_body_adapter_xyz": [0.0, 0.0, 0.0],
            "self_body_adapter_rpy": [0.0, 0.0, 0.0],
            "self_body_camera_xyz": [0.0, 0.0, 0.0],
            "self_body_camera_rpy": [0.0, 0.0, 0.0],
            # Accepted-detection predicate (PF-R8 A1): backproject each
            # cargo bbox centre onto the workspace ground plane and accept
            # it when it lands in the pickup workspace region. Static
            # measured geometry of the same kind the detector crops with;
            # per-trial spawner geometry stays forbidden.
            "workspace_accept_enabled": False,
            "workspace_center_xy": [-1.0, 0.0],
            "workspace_half_extents": [0.5, 0.5],
            "workspace_plane_z": 0.86,
            "workspace_margin_m": 0.15,
            "workspace_world_frame": "world",
            "input.color_image": "/luggage/preprocessed/camera/color/image",
            "input.camera_info": "/luggage/preprocessed/camera/color/camera_info",
            "output.mask": "/luggage/semantic/mask",
            "output.overlay": "/luggage/semantic/overlay",
            "output.instance_mask": "/luggage/semantic/instance_mask",
            "output.yolo_detections": "/luggage/semantic/yolo_detections",
            "output.stats": "~/stats_json",
            "current_box_topic": "/luggage/current_box",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        prompts = [str(p) for p in self.get_parameter("prompts").value]
        labels = [int(v) for v in self.get_parameter("class_mapping_labels").value]
        if labels and len(labels) != len(prompts):
            raise RuntimeError(
                "class_mapping_labels length %d != prompts length %d"
                % (len(labels), len(prompts)))
        class_mapping = dict(zip(prompts, labels)) if labels else None

        config = {
            "backend": self.get_parameter("backend").value,
            "model_name": self._resolve_model(
                self.get_parameter("model_name").value),
            "prompts": prompts,
            "class_mapping": class_mapping,
            "confidence_threshold": float(
                self.get_parameter("confidence_threshold").value),
            "robot_arm_confidence_threshold": float(
                self.get_parameter("robot_arm_confidence_threshold").value),
            "cargo_min_confidence": float(
                self.get_parameter("cargo_min_confidence").value),
            "device": self.get_parameter("device").value,
            "temporal_window_frames": int(
                self.get_parameter("temporal_window_frames").value),
            "temporal_min_positive_ratio": float(
                self.get_parameter("temporal_min_positive_ratio").value),
            "temporal_scene_change_mad": float(
                self.get_parameter("temporal_scene_change_mad").value),
            "temporal_bbox_iou_reset": float(
                self.get_parameter("temporal_bbox_iou_reset").value),
            "sam2": {
                "checkpoint": self.get_parameter("sam2.checkpoint").value,
                "model_type": self.get_parameter("sam2.model_type").value,
            },
            "self_body_row_start_frac": float(
                self.get_parameter("self_body_row_start_frac").value),
            # [ST09-I S5.7-6] with require_backend set, a construction
            # failure raises the NAMED error (no silent stub fallback);
            # the stats-prefix check below stays as the belt-and-braces.
            "require_backend": str(
                self.get_parameter("require_backend").value),
        }
        self._segmenter = build_segmenter(config)
        self._pickup_region = None
        region_file = self.get_parameter("pickup_region_file").value
        if region_file:
            from luggage_perception.pickup_region import PickupRegion
            self._pickup_region = PickupRegion.load(region_file)
            self._segmenter.temporal_gate = None
            self.get_logger().info(f"Measured pickup only: {self._pickup_region}")
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._workspace_accept = bool(
            self.get_parameter("workspace_accept_enabled").value)
        self._workspace_center = [
            float(v) for v in self.get_parameter("workspace_center_xy").value]
        self._workspace_half = [
            float(v) for v in
            self.get_parameter("workspace_half_extents").value]
        self._workspace_plane_z = float(
            self.get_parameter("workspace_plane_z").value)
        self._workspace_margin = float(
            self.get_parameter("workspace_margin_m").value)
        self._workspace_world_frame = str(
            self.get_parameter("workspace_world_frame").value)
        backend = self._segmenter.last_stats["backend"]
        require = str(self.get_parameter("require_backend").value)
        if not backend_matches_require(backend, require):
            raise RuntimeError(
                "semantic backend %r does not match require_backend %r"
                % (backend, require))
        self._max_interval = (
            0.0 if float(self.get_parameter("max_rate_hz").value) <= 0.0
            else 1.0 / float(self.get_parameter("max_rate_hz").value))
        self._overlay_ok = bool(self.get_parameter("publish_overlay").value)
        stats_hz = float(self.get_parameter("stats_publish_hz").value)
        self._stats_interval_sec = 0.0 if stats_hz <= 0.0 else 1.0 / stats_hz
        self._stats_dirty = False
        self._last_stats_pub = 0.0
        self._pending_stats = None
        self._overlay_missing_warned = False
        self._drop_count = 0
        self._camera_info = None
        self._self_body_source = "none"
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._box_id = ""
        self._box_generation = 0
        self._ingest = SegmenterIngest()
        self._last_hw = None
        self._last_frame_id = "camera_depth_optical_frame"
        self._last_stamp = None
        self._camera = CameraTimeline()
        self._yolo_seq = 0
        self._inference_count = 0
        self._request = None
        self._event_driven = self.get_parameter("pickup_mode").value == "event"
        if self._event_driven:
            from luggage_perception.ros_pickup_observation import WINDOW_TOPIC, window_qos
            self.create_subscription(String, WINDOW_TOPIC, self._on_window, window_qos())

        sensor_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        # Keep only the latest colour frame. A depth-10 queue made the mask
        # stamp ~0.5 s old while this callback ran; the point filter then
        # published cargo on that stamp after the detector had already
        # evicted the matching depth, so DetectLuggage found no pick point.
        colour_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        mask_qos = QoSProfile(
            depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        stream_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        stats_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        output = pickup_outputs(self, local)
        self._mask_pub = output(
            Image, self.get_parameter("output.mask").value, mask_qos)
        self._overlay_pub = self.create_publisher(
            Image, self.get_parameter("output.overlay").value, mask_qos)
        # Match the detector's RELIABLE instance-mask subscription.
        # BEST_EFFORT subscribers remain compatible with a RELIABLE publisher.
        instance_qos = QoSProfile(
            depth=15,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)
        self._instance_pub = output(
            Image, self.get_parameter("output.instance_mask").value,
            instance_qos)
        self._yolo_pub = output(
            YoloDetections,
            self.get_parameter("output.yolo_detections").value,
            stream_qos)
        self._stats_pub = self.create_publisher(
            String, self.get_parameter("output.stats").value, stats_qos)
        # Per-frame mask identity. Not throttled: stats_json keeps one
        # pending record, which drops the frames between publishes.
        self._mask_trace_pub = self.create_publisher(
            String, "~/mask_trace", QoSProfile(
                depth=50, reliability=ReliabilityPolicy.RELIABLE))

        subscribe = pickup_inputs(self, local)
        subscribe(
            Image, self.get_parameter("input.color_image").value,
            self._on_image, colour_qos)
        subscribe(
            CameraInfo, self.get_parameter("input.camera_info").value,
            self._on_camera_info, sensor_qos)
        self.create_subscription(
            String, self.get_parameter("current_box_topic").value,
            self._on_current_box, stats_qos)
        self._rebuild_self_body_mask()
        if self._stats_interval_sec > 0.0:
            self.create_timer(0.5, self._on_stats_timer)

        floors = confidence_floors(self._segmenter)
        self.get_logger().info(
            "semantic_segmenter ready (backend=%s, prompts=%d, self_body=%s, "
            "temporal_window=%s, publish_overlay=%s, "
            "confidence_threshold=%.3f, cargo_min_confidence=%.3f, "
            "robot_arm_confidence_threshold=%.3f)"
            % (backend, len(prompts), self._self_body_source,
               getattr(self._segmenter.temporal_gate, "window_size", 0),
               self._overlay_ok,
               floors["confidence_threshold"],
               floors["cargo_min_confidence"],
               floors["robot_arm_confidence_threshold"]))

    def _on_set_parameters(self, params):
        """Live-tune YOLO / cargo / robot-arm floors without a restart."""
        result = SetParametersResult(successful=True)
        for param in params:
            if param.name == "publish_overlay":
                self._overlay_ok = bool(param.value)
                self._overlay_missing_warned = False
                self.get_logger().info(
                    "live publish_overlay = %s" % self._overlay_ok)
                continue
            if param.name not in LIVE_CONFIDENCE_PARAMS:
                continue
            ok, reason = set_live_confidence_param(
                self._segmenter, param.name, param.value)
            if not ok:
                result.successful = False
                result.reason = reason
                return result
            self.get_logger().info(
                "live %s = %.3f" % (param.name, float(param.value)))
        return result

    @staticmethod
    def _resolve_model(model_name):
        """Bare filenames resolve against the package share models dir so a
        missing local file never triggers ultralytics' network download."""
        import os
        if os.path.isfile(model_name):
            return model_name
        candidate = os.path.join(
            get_package_share_directory("luggage_perception"),
            "models", os.path.basename(model_name))
        if os.path.isfile(candidate):
            return candidate
        return model_name

    def _on_camera_info(self, msg):
        self._camera_info = msg
        self._rebuild_self_body_mask()

    def _on_current_box(self, msg):
        box_id, generation = parse_current_box_payload(msg.data)
        if not self._ingest.note_epoch(box_id, generation):
            return
        self._box_id = box_id
        self._box_generation = generation
        self._reset_temporal_state()
        if not self._event_driven:
            self._publish_empty_epoch()

    def _reset_temporal_state(self):
        self._pending_stats = None
        self._stats_dirty = False
        gate = getattr(self._segmenter, "temporal_gate", None)
        if gate is not None:
            gate.reset()

    def _publish_empty_epoch(self):
        if self._last_hw is None:
            return
        height, width = self._last_hw
        stamp = self._last_stamp
        if stamp is None:
            stamp = self.get_clock().now().to_msg()
        frame_id = self._last_frame_id
        zeros = np.zeros((height, width), dtype=np.uint8)
        self._mask_pub.publish(adapters.mask_msg_from_array(
            zeros, stamp, frame_id))
        self._instance_pub.publish(adapters.instance_mask_msg_from_array(
            np.zeros((height, width), dtype=np.uint16), stamp, frame_id))
        self.get_logger().info(
            "semantic_segmenter: epoch reset generation=%s id=%r"
            % (self._box_generation, self._box_id))

    def _mesh_paths(self):
        names = [str(n) for n in self.get_parameter("self_body_meshes").value
                 if str(n)]
        pkg = str(self.get_parameter("self_body_mesh_package").value)
        rel = str(self.get_parameter("self_body_mesh_dir").value)
        try:
            root = os.path.join(get_package_share_directory(pkg), rel)
        except Exception:
            return []
        return [os.path.join(root, name) for name in names
                if os.path.isfile(os.path.join(root, name))]

    def _panel_to_optical(self):
        cam = str(self.get_parameter("self_body_camera_frame").value)
        panel = str(self.get_parameter("self_body_panel_frame").value)
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                cam, panel, rclpy.time.Time())
            trans = tf_msg.transform.translation
            rot = tf_msg.transform.rotation
            return matrix_from_translation_quaternion(
                (trans.x, trans.y, trans.z),
                (rot.x, rot.y, rot.z, rot.w)), "tf"
        except TransformException:
            pass
        xyz_a = list(self.get_parameter("self_body_adapter_xyz").value)
        rpy_a = list(self.get_parameter("self_body_adapter_rpy").value)
        xyz_c = list(self.get_parameter("self_body_camera_xyz").value)
        rpy_c = list(self.get_parameter("self_body_camera_rpy").value)
        if len(xyz_a) != 3 or len(xyz_c) != 3:
            return None, None
        return optical_from_panel_matrix(xyz_a, rpy_a, xyz_c, rpy_c), "urdf_chain"

    def _rebuild_self_body_mask(self):
        if not bool(self.get_parameter("self_body_from_mesh").value):
            return
        paths = self._mesh_paths()
        if not paths:
            return
        info = self._camera_info
        if info is not None and info.width > 0 and info.height > 0:
            fx, fy = float(info.k[0]), float(info.k[4])
            cx, cy = float(info.k[2]), float(info.k[5])
            width, height = int(info.width), int(info.height)
        else:
            fx = fy = 337.22194822727283
            cx, cy = 320.0, 240.0
            width, height = 640, 480
        t_mat, source = self._panel_to_optical()
        if t_mat is None:
            return
        key = (width, height, round(fx, 3), round(fy, 3), source)
        if (key == getattr(self, "_self_body_key", None)
                and self._segmenter.self_body_mask is not None):
            return
        origin = [float(v) for v in
                  self.get_parameter("self_body_mesh_origin").value]
        dilate = int(self.get_parameter("self_body_dilate_px").value)
        try:
            mask = panel_mask_from_meshes(
                paths, origin, t_mat, fx, fy, cx, cy, width, height, dilate)
        except (IOError, ValueError, OSError) as exc:
            self._warn_throttled("self-body mesh mask failed: %s" % exc)
            return
        if not mask.any():
            self._warn_throttled("self-body mesh mask is empty")
            return
        prev = self._self_body_source
        self._segmenter.self_body_mask = mask
        self._self_body_source = source
        self._self_body_key = key
        if prev != source:
            self.get_logger().info(
                "suction-panel mask %d px source=%s" % (int(mask.sum()), source))

    # ------------------------------------------------------------------

    def _workspace_ctx_for(self, stamp_msg, frame_id):
        """WorkspaceAcceptanceContext for one frame, or None.

        Uses live camera_info intrinsics and a stamped TF lookup (no
        latest-TF fallback, sensor-frames-and-timing rule). Any miss leaves
        the predicate unavailable, which fails open with a recorded reason.
        """
        if not self._workspace_accept:
            return None
        info = self._camera_info
        if info is None or info.width <= 0 or info.height <= 0:
            return None
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                self._workspace_world_frame,
                frame_id or "camera_depth_optical_frame",
                rclpy.time.Time.from_msg(stamp_msg))
        except (TransformException, ValueError):
            return None
        trans = tf_msg.transform.translation
        rot = tf_msg.transform.rotation
        matrix = matrix_from_translation_quaternion(
            (trans.x, trans.y, trans.z),
            (rot.x, rot.y, rot.z, rot.w))
        # matrix_from_translation_quaternion returns a 4x4 homogeneous
        # optical->world matrix; WorkspaceAcceptanceContext wants row-major
        # 3x4 (R|t).
        optical_to_world = tuple(
            tuple(float(matrix[r][c]) for c in range(4)) for r in range(3))
        return WorkspaceAcceptanceContext(
            fx=float(info.k[0]),
            fy=float(info.k[4]),
            cx=float(info.k[2]),
            cy=float(info.k[5]),
            plane_z=self._workspace_plane_z,
            center_xy=tuple(self._workspace_center),
            half_xy=tuple(self._workspace_half),
            margin=self._workspace_margin,
            optical_to_world=optical_to_world,
        )

    def _on_window(self, message):
        self._request = None
        try:
            window = json.loads(message.data)
            if not window:
                return
            identity = (str(window['instance_id']), int(window['generation']))
            self._request = (str(window['request_id']), identity,
                             int(window['after_ns']), int(window['deadline_ns']))
        except (ValueError, KeyError, TypeError):
            self._warn_throttled("Invalid pickup window")
            return
        self._reset_temporal_state()
        self._last_stamp = None

    def _on_image(self, msg):
        if self._event_driven:
            if self._request is None:
                return
            _, identity, after_ns, deadline_ns = self._request
            if (time.monotonic_ns() >= deadline_ns
                    or identity != (self._box_id, self._box_generation)
                    or adapters.stamp_key_ns(msg.header.stamp) <= after_ns):
                return
        recv_wall = time.time()
        frame = adapters.rgb_frame_from_msg(msg)
        if frame is None:
            self._warn_throttled(
                "dropping color image with encoding %s" % msg.encoding)
            return
        stamp = msg.header.stamp
        stamp_ns = adapters.stamp_key_ns(stamp)
        if self._camera.observe("rgb", stamp_ns):
            self._reset_temporal_state()
        elif self._max_interval > 0 and self._last_stamp is not None:
            elapsed_ns = stamp_ns - adapters.stamp_key_ns(self._last_stamp)
            if elapsed_ns < round(self._max_interval * NS):
                self._drop_count += 1
                return
        self._last_hw = (int(frame.image.shape[0]), int(frame.image.shape[1]))
        self._last_frame_id = frame.frame_id or self._last_frame_id
        self._last_stamp = stamp
        if self._segmenter.self_body_mask is None:
            self._rebuild_self_body_mask()

        t0 = time.perf_counter()
        self._segmenter.workspace_ctx = self._workspace_ctx_for(
            stamp, frame.frame_id or self._last_frame_id)
        t_ws = time.perf_counter()
        obs = self._ingest.assemble(frame)
        t_asm = time.perf_counter()
        rgb_image = normalize_rgb_image(frame.image, frame.encoding)
        self._inference_count += 1
        self._segmenter.update(
            rgb_image, frame.stamp, frame.frame_id,
            generation=obs.generation, instance_id=obs.instance_id,
            stamp_key=obs.stamp_key)
        t_upd = time.perf_counter()
        out = self._segmenter.copy_output()
        if self._pickup_region is not None:
            out = self._pickup_region.apply(out)
        t_copy = time.perf_counter()
        stamp = adapters.acquisition_stamp(out.stamp_key, out.stamp)
        pub_ms = (t_copy - t0) * 1000.0

        # The label triggers the depth join. Queue the matching instance first.
        if out.instance_map is not None:
            self._instance_pub.publish(adapters.instance_mask_msg_from_array(
                out.instance_map, stamp, out.frame_id))
        self._mask_pub.publish(adapters.mask_msg_from_array(
            out.label_map, stamp, out.frame_id))
        t_mask = time.perf_counter()
        self._node_stage_ms = {
            "workspace": round((t_ws - t0) * 1000.0, 2),
            "assemble": round((t_asm - t_ws) * 1000.0, 2),
            "update": round((t_upd - t_asm) * 1000.0, 2),
            "copy_output": round((t_copy - t_upd) * 1000.0, 2),
            "mask_publish": round((t_mask - t_copy) * 1000.0, 2),
        }
        if not self._event_driven or self._mask_trace_pub.get_subscription_count():
            self._publish_mask_trace(out)
        self._publish_yolo(out, stamp)
        t_yolo = time.perf_counter()
        self._node_stage_ms["yolo_publish"] = round((t_yolo - t_mask) * 1000.0, 2)
        if not self._event_driven or self._overlay_pub.get_subscription_count():
            self._publish_overlay(rgb_image, out, stamp, pub_ms=pub_ms)
        self._publish_stats(out, recv_wall=recv_wall)

    def _on_stats_timer(self):
        import time as _time
        now = _time.monotonic()
        if (not self._stats_dirty
                or now - self._last_stats_pub < self._stats_interval_sec):
            return
        record = self._pending_stats
        if record is None:
            return
        self._stats_dirty = False
        self._last_stats_pub = now
        self._pending_stats = None
        self._stats_pub.publish(String(data=json.dumps(record, sort_keys=True)))

    def _publish_mask_trace(self, out):
        """Stamp, generation, and nonzero counts for one mask frame."""
        label_map = getattr(out, "label_map", None)
        instance_map = getattr(out, "instance_map", None)
        record = {
            "kind": "mask",
            "stamp_key": out.stamp_key,
            "stamp": float(getattr(out, "stamp", 0.0) or 0.0),
            "generation": int(getattr(out, "generation", 0) or 0),
            "instance_id": str(getattr(out, "instance_id", "") or ""),
            "mask_nonzero": (
                0 if label_map is None else int(np.count_nonzero(label_map))),
            "instance_nonzero": (
                None if instance_map is None
                else int(np.count_nonzero(instance_map))),
            "n_detections": int(len(getattr(out, "detections", None) or ())),
        }
        try:
            self._mask_trace_pub.publish(String(
                data=json.dumps(record, sort_keys=True)))
        except Exception as exc:  # noqa: BLE001 - trace must not stop masks
            self._warn_throttled("mask_trace publish failed: %s" % exc)

    def _publish_yolo(self, out, stamp):
        msg = YoloDetections()
        msg.header.stamp = stamp
        msg.header.frame_id = out.frame_id or self._last_frame_id
        msg.frame_seq = self._yolo_seq
        self._yolo_seq += 1
        msg.generation = int(getattr(out, "generation", 0) or 0)
        msg.instance_id = str(getattr(out, "instance_id", "") or "")
        height, width = out.label_map.shape[:2]
        msg.image_width = int(width)
        msg.image_height = int(height)
        msg.backend = str((out.stats or {}).get("backend", ""))
        for fields in yolo_box_fields_from_detections(out.detections):
            box = YoloBox()
            box.label = int(fields["label"])
            box.prompt = str(fields["prompt"])
            box.confidence = float(fields["confidence"])
            box.bbox = [int(v) for v in fields["bbox"]]
            box.held = bool(fields["held"])
            msg.detections.append(box)
        self._yolo_pub.publish(msg)

    def _publish_overlay(self, rgb_image, out, stamp, pub_ms=None):
        if not self._overlay_ok:
            return
        try:
            bgr = draw_detections_overlay(rgb_image, list(out.detections))
            now_sec = self.get_clock().now().nanoseconds / 1e9
            infer_ms = (out.stats or {}).get("inference_ms")
            lines, meta = timestamp_banner_lines(
                out.stamp, out.stamp, dump_stamp=now_sec,
                infer_ms=infer_ms, pub_ms=pub_ms)
            bgr = draw_timestamp_banner(
                bgr, lines, aligned=bool(meta.get("aligned")), is_bgr=True)
        except ImportError:
            if not self._overlay_missing_warned:
                self.get_logger().warning(
                    "cv2 unavailable: overlay disabled")
                self._overlay_missing_warned = True
            self._overlay_ok = False
            return
        overlay = Image()
        overlay.header.stamp = stamp
        overlay.header.frame_id = out.frame_id
        overlay.height = int(bgr.shape[0])
        overlay.width = int(bgr.shape[1])
        overlay.encoding = "bgr8"
        overlay.is_bigendian = 0
        overlay.step = overlay.width * 3
        overlay.data.frombytes(bgr.tobytes())
        self._overlay_pub.publish(overlay)

    def _stats_record(self, out, recv_wall=None):
        """Complete stats payload for one segmenter output.

        Consumers correlate on ``generation`` / ``instance_id`` and measure
        latency from the detect stamps, so every publish path must carry them.
        """
        record = dict(out.stats)
        record["inference_count"] = getattr(self, "_inference_count", 0)
        if getattr(self, "_request", None):
            record["request_id"] = self._request[0]
        stage = dict(record.get("stage_ms") or {})
        stage.update(getattr(self, "_node_stage_ms", {}) or {})
        record["stage_ms"] = stage
        record["stamp"] = out.stamp
        record["stamp_key"] = getattr(out, "stamp_key", None)
        record["mask_stamp"] = out.stamp
        record["image_stamp"] = out.stamp
        record["frame_id"] = out.frame_id
        record["detect_sim_stamp"] = (
            self.get_clock().now().nanoseconds / 1e9)
        record["detect_wall_sec"] = time.time()
        if recv_wall is not None:
            record["recv_wall_sec"] = float(recv_wall)
        record["rate_limited_drops"] = self._drop_count
        record["self_body_source"] = self._self_body_source
        record["generation"] = int(getattr(out, "generation", 0) or 0)
        record["instance_id"] = str(getattr(out, "instance_id", "") or "")
        if self._segmenter.self_body_mask is not None:
            record["self_body_pixels"] = int(self._segmenter.self_body_mask.sum())
        return record

    def _publish_stats(self, out, recv_wall=None):
        record = self._stats_record(out, recv_wall)
        if self._stats_interval_sec > 0.0:
            # Rate-limit serialization, not content. Building the dict is
            # cheap; json.dumps is what PF-R9 g2 moved onto the timer. The
            # timer publishes this exact record, so a consumer waiting on
            # generation/instance_id cannot be starved by the rate limit.
            self._pending_stats = record
            self._stats_dirty = True
            return
        self._stats_pub.publish(String(data=json.dumps(record, sort_keys=True)))

    def _warn_throttled(self, text):
        now = self.get_clock().now().nanoseconds
        last = getattr(self, "_warn_ns", 0)
        if now - last > 5e9:
            self.get_logger().warning(text)
            self._warn_ns = now


def main(argv=None):
    from luggage_perception.standalone_runtime import perception_runtime

    with perception_runtime(argv) as spin:
        node = SemanticSegmenterNode()
        executor = SingleThreadedExecutor()
        try:
            spin(node, executor)
        finally:
            node.destroy_node()


if __name__ == "__main__":
    main()
