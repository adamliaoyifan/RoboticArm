#!/usr/bin/env python3
"""Semantic point filter node (ROS 2 Humble port).

Routes the preprocessed depth cloud through the semantic label mask:
pixels labelled cargo go to ``/luggage/semantic/cargo_points`` (the
detector's input), obstacle labels to ``/luggage/semantic/obstacle_points``.

This is deliberately much thinner than the ROS 1 node: frame conversion,
inf filtering and slop-based pairing all live in the preprocessor now. The
only alignment logic here is an **exact** ``(sec, nanosec)`` stamp join
between the cloud and the mask - both inherit the preprocessor's RGB
primary stamp, so the keys match by construction. Approximate-time pairing
is not allowed downstream of the preprocessor
(docs/architecture/sensor_data_pipeline.md).

``fallback_to_raw`` from the ROS 1 node is deliberately gone: an
unfiltered cloud must never be published as cargo geometry (acceptance
criterion). No mask -> no cargo cloud, reason recorded in stats.

Intrinsics come from the live ``camera_info`` (preferred; in simulation the
preprocessor feeds both slots from the single gz camera_info, which is
self-consistent with ``extrinsics_source: identity``). A realsense yaml is
only an offline fallback for ``extrinsics_source: config`` on real
hardware.
"""

from __future__ import division

import json
import os
import threading
from luggage_perception.allocator_maintenance import start_malloc_trim_timer as _start_malloc_trim_timer
import time

import numpy as np
import rclpy
from luggage_perception.local_pickup import pickup_inputs, pickup_outputs
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from luggage_perception import ros_message_adapters as adapters
from luggage_perception.cargo_instance_tracker import (
    SOURCE_EMPTY,
    SOURCE_MEASURE,
    CargoInstanceTracker,
    parse_current_box_payload,
    rotation_from_xyzw,
    transform_points,
    xyz_array,
)
from luggage_perception.luggage_box_estimator import voxel_downsample
from luggage_perception.cargo_view_integration import untracked_xyz
from luggage_perception.stamp_ring_buffer import CameraTimeline
from luggage_perception.join_boundary_trace import (
    JoinBoundaryTrace,
    epochs_match,
)
from luggage_perception.semantic_point_filter import (
    CameraIntrinsics,
    DepthToColorExtrinsics,
    JoinStampTracker,
    SemanticPointFilter,
)


def _stamp_key(msg):
    return (msg.header.stamp.sec, msg.header.stamp.nanosec)


def _key_ns(key):
    return int(key[0]) * 1000000000 + int(key[1])


def _stamp_to_tf_time(stamp):
    """ROS stamp message -> rclpy Time for stamped TF lookups (PF-R3)."""
    return rclpy.time.Time(
        seconds=int(stamp.sec), nanoseconds=int(stamp.nanosec))


class SemanticPointFilterNode(Node):

    def __init__(self, local=None):
        super().__init__("semantic_point_filter")
        defaults = {
            "input.depth_image": "/luggage/preprocessed/camera/depth/image",
            "input.mask": "/luggage/semantic/mask",
            "input.instance_mask": "/luggage/semantic/instance_mask",
            "input.yolo_detections": "/luggage/semantic/yolo_detections",
            "input.camera_info": "/luggage/preprocessed/camera/color/camera_info",
            "output.cargo_points": "/luggage/semantic/cargo_points",
            "output.obstacle_points": "/luggage/semantic/obstacle_points",
            "output.cargo_points_untracked": "/luggage/semantic/cargo_points_untracked",
            "publish_untracked_cargo": False,
            "untracked_include_obstacle": False,
            "output.stats": "~/stats_json",
            "output.cargo_voxel_size": 0.0,
            "cargo_labels": [2],
            "obstacle_labels": [2, 4],
            # "identity" (gz: color and depth are one sensor) | "config"
            # (real D435: depth_to_color from the realsense yaml).
            "extrinsics_source": "identity",
            "realsense_extrinsics_config": "",
            "buffer_maxlen": 10,
            "output_pixel_stride": 2,
            "cargo_grow_depth_tol_mm": 30,
            "cargo_grow_max_pixels": 60000,
            "cargo_grow_max_radius_px": 400,
            "cargo_grow_search_radius_px": 400,
            "cargo_grow_raise_mm": 50,
            # PF-R9 B5: stats serialization moved off the per-callback path
            # onto a timer (0 keeps the legacy per-call behaviour for unit
            # tests).
            "stats_publish_hz": 1.0,
            "world_frame": "world",
            "associate_radius_m": 0.15,
            "current_box_topic": "/luggage/current_box",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self._cargo_labels = [
            int(v) for v in self.get_parameter("cargo_labels").value]
        self._obstacle_labels = [
            int(v) for v in self.get_parameter("obstacle_labels").value]
        self._cargo_voxel_size = max(
            0.0, float(self.get_parameter("output.cargo_voxel_size").value))
        self._buffer_maxlen = max(2, int(self.get_parameter("buffer_maxlen").value))
        self._pixel_stride = max(
            1, int(self.get_parameter("output_pixel_stride").value))
        self._grow_depth_tol_mm = max(
            0, int(self.get_parameter("cargo_grow_depth_tol_mm").value))
        self._grow_max_pixels = max(
            0, int(self.get_parameter("cargo_grow_max_pixels").value))
        self._grow_max_radius_px = max(
            0, int(self.get_parameter("cargo_grow_max_radius_px").value))
        self._grow_search_radius_px = max(
            0, int(self.get_parameter("cargo_grow_search_radius_px").value))
        self._grow_raise_mm = max(
            0, int(self.get_parameter("cargo_grow_raise_mm").value))
        self._world_frame = str(self.get_parameter("world_frame").value)
        self._publish_untracked_cargo = bool(
            self.get_parameter("publish_untracked_cargo").value)
        self._untracked_include_obstacle = bool(
            self.get_parameter("untracked_include_obstacle").value)
        stats_hz = float(self.get_parameter("stats_publish_hz").value)
        self._stats_publish_interval_sec = (
            0.0 if stats_hz <= 0.0 else 1.0 / stats_hz)
        self._stats_dirty = False

        extrinsics = self._load_extrinsics()
        self._intrinsics = None          # from live camera_info
        self._extrinsics = extrinsics
        self._filter = None              # built once intrinsics arrive
        self._join_stamps = JoinStampTracker()
        self._tracker = CargoInstanceTracker(
            associate_radius_m=float(
                self.get_parameter("associate_radius_m").value))
        self._boundary = JoinBoundaryTrace(maxlen=128)
        self._lock = threading.RLock()
        # Sensor callbacks are exclusive so 307k-point joins cannot pile up
        # (Reentrant + MultiThreadedExecutor previously spawned ~70 threads
        # and froze /stats_json). current_box is a *different* exclusive
        # group so epoch reset can run while a join is in numpy.
        self._group = MutuallyExclusiveCallbackGroup()
        self._box_group = MutuallyExclusiveCallbackGroup()
        self._tf_buffer = Buffer()
        # Humble TransformListener(spin_thread=True) does add_node(node) on a
        # dedicated executor. That cannot be *this* node (main() also adds it
        # to MultiThreadedExecutor → "Node already added to an executor").
        # A sidecar node is the Humble-equivalent of the plan's spin_thread.
        # use_global_arguments=False: launch -r __node:=... must not rename
        # this sidecar, or ros2 node list reports a duplicate name.
        self._tf_node = Node(
            "semantic_point_filter_tf", use_global_arguments=False)
        self._tf_listener = TransformListener(
            self._tf_buffer, self._tf_node, spin_thread=True)
        self._last_depth_stamp = None
        self._last_depth_frame = "camera_depth_optical_frame"
        # Detector keeps raw depth for 1 s / 15 frames. A cargo cloud whose
        # stamp is already this far behind the newest depth misses that
        # buffer and DetectLuggage has no depth for the pick point.
        self._max_join_lag_ns = 200000000

        # Exact-stamp join buffers (bounded, oldest evicted first).
        self._depths = {}
        self._masks = {}
        self._instances = {}
        self._mask_identities = {}
        self._camera = CameraTimeline()
        self._counts = {"depth": 0, "mask": 0, "instance": 0,
                        "joined": 0, "processed": 0, "no_intrinsics": 0,
                        "mask_decode_fail": 0, "depth_decode_fail": 0,
                        "epoch_reset": 0, "epoch_discard": 0, "tf_miss": 0,
                        "depth_waiting_for_mask": 0,
                        "mask_waiting_for_depth": 0,
                        "depth_buffer_evicted": 0,
                        "mask_buffer_evicted": 0,
                        "instance_buffer_evicted": 0,
                        "stale_depth_dropped": 0,
                        "stale_mask_dropped": 0,
                        "stale_instance_dropped": 0,
                        "stale_join_lag_dropped": 0,
                        "depth_horizon_evicted": 0,
                        "obstacle_publish_count": 0,
                        "obstacle_publish_skipped": 0,
                        "untracked_publish_count": 0,
                        "untracked_point_count": 0}
        self._last_stage_ms = {}

        sensor_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        # Aligned-depth input rides its own deeper transport queue: with a
        # depth-1 queue, frames arriving while a join callback runs (21 ms
        # measured) were dropped before the app-level 15-entry buffer ever
        # saw them (PF-R9 g2 D4 repair).
        depth_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        # camera_info from the preprocessor is also best-effort sensor data.
        stats_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        output = pickup_outputs(self, local)
        self._cargo_pub = output(
            PointCloud2, self.get_parameter("output.cargo_points").value,
            sensor_qos)
        self._obstacle_pub = self.create_publisher(
            PointCloud2, self.get_parameter("output.obstacle_points").value,
            sensor_qos)
        self._untracked_pub = None
        if self._publish_untracked_cargo:
            self._untracked_pub = self.create_publisher(
                PointCloud2,
                self.get_parameter("output.cargo_points_untracked").value,
                sensor_qos)
        self._stats_pub = self.create_publisher(
            String, self.get_parameter("output.stats").value, stats_qos)
        # One compact record per epoch or processed join. Reliable so the
        # eval driver can keep the authorization window; this is not the
        # throttled stats blob.
        trace_qos = QoSProfile(
            depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self._trace_pub = self.create_publisher(
            String, "~/join_trace", trace_qos)

        subscribe = pickup_inputs(self, local)
        subscribe(
            Image, self.get_parameter("input.depth_image").value,
            self._on_depth, depth_qos, callback_group=self._group)
        subscribe(
            Image, self.get_parameter("input.mask").value, self._on_mask,
            sensor_qos, callback_group=self._group)
        subscribe(
            Image, self.get_parameter("input.instance_mask").value,
            self._on_instance, sensor_qos, callback_group=self._group)
        subscribe(
            CameraInfo, self.get_parameter("input.camera_info").value,
            self._on_camera_info, sensor_qos, callback_group=self._group)
        from luggage_perception.ros_hardware_pickup import pickup_input
        self._hardware_epoch = pickup_input(
            self, self._set_epoch, self._on_current_box, stats_qos, self._box_group)
        if self._hardware_epoch is not None:
            from luggage_msgs.msg import YoloDetections
            subscribe(YoloDetections, self.get_parameter("input.yolo_detections").value,
                      self._on_mask_identity, sensor_qos, callback_group=self._group)

        if self._stats_publish_interval_sec > 0.0:
            # PF-R9 B5: serialize stats off the sensor-callback path.
            self.create_timer(
                self._stats_publish_interval_sec, self._on_stats_timer)

        self.get_logger().info(
            "semantic_point_filter ready (extrinsics=%s, cargo_labels=%s)"
            % (self.get_parameter("extrinsics_source").value, self._cargo_labels))

    def _on_stats_timer(self):
        if not self._stats_dirty:
            return
        self._stats_dirty = False
        with self._lock:
            self._publish_stats_now()

    # ------------------------------------------------------------------
    # Config
    # ------------------------------------------------------------------

    def _load_extrinsics(self):
        source = str(self.get_parameter("extrinsics_source").value)
        if source == "identity":
            return DepthToColorExtrinsics.identity()
        if source == "config":
            path = str(self.get_parameter("realsense_extrinsics_config").value)
            if not path:
                raise RuntimeError(
                    "extrinsics_source=config requires realsense_extrinsics_config")
            import yaml
            with open(path, "r", encoding="utf-8") as handle:
                data = yaml.safe_load(handle)
            section = data.get("camera", {}).get("extrinsics", {})
            return DepthToColorExtrinsics.from_dict(
                section.get("depth_to_color", {}))
        raise RuntimeError("unknown extrinsics_source %r" % source)

    # ------------------------------------------------------------------
    # Subscriptions + exact-stamp join
    # ------------------------------------------------------------------

    def _on_camera_info(self, msg):
        frame = adapters.camera_info_frame_from_msg(msg)
        intr = CameraIntrinsics(
            frame.fx, frame.fy, frame.cx, frame.cy, frame.width, frame.height,
            distortion_coeffs=list(frame.distortion_coeffs),
            distortion_model=frame.distortion_model,
        )
        with self._lock:
            if self._intrinsics is None or (
                    intr.fx, intr.fy, intr.cx, intr.cy) != (
                    self._intrinsics.fx, self._intrinsics.fy,
                    self._intrinsics.cx, self._intrinsics.cy):
                self._filter = SemanticPointFilter(
                    intr, intr, self._extrinsics,
                    self._cargo_labels, self._obstacle_labels,
                    grow_depth_tol_mm=self._grow_depth_tol_mm,
                    grow_max_pixels=self._grow_max_pixels,
                    grow_max_radius_px=self._grow_max_radius_px,
                    grow_search_radius_px=self._grow_search_radius_px,
                    grow_raise_mm=self._grow_raise_mm)
                # A decimated cargo cloud cannot exceed this bound.  Reserve
                # the tracker once instead of retaining a new exact-sized
                # float64 cloud whenever the mask area changes.
                capacity = (
                    intr.width * intr.height + self._pixel_stride - 1
                ) // self._pixel_stride
                self._tracker.reserve_points(capacity)
            self._intrinsics = intr

    def _on_depth(self, msg):
        key = _stamp_key(msg)
        with self._lock:
            epoch = getattr(self, "_hardware_epoch", None)
            if epoch is not None and not epoch.accepts_stamp(msg.header.stamp):
                self._counts["epoch_discard"] += 1
                return
            self._note_camera_stamp("depth", key)
            self._counts["depth"] += 1
            self._last_depth_stamp = msg.header.stamp
            self._last_depth_frame = msg.header.frame_id or self._last_depth_frame
            self._join_stamps.note_depth(adapters.stamp_to_sec(msg.header.stamp))
            self._store(self._depths, key, msg, "depth_buffer_evicted")
            joined = self._take_newest_join()
            if joined is None:
                if key not in self._masks:
                    self._counts["depth_waiting_for_mask"] += 1
                    self._join_stamps.note_depth_waiting_for_mask()
                self._publish_stats()
                return
        self._process_joined(*joined)

    def _on_mask_identity(self, msg):
        # Images have no generation field. Require the co-stamped segmenter
        # record before committing a hardware join, in either delivery order.
        with self._lock:
            identity = (msg.instance_id, msg.generation)
            if (not self._hardware_epoch.accepts_stamp(msg.header.stamp)
                    or identity != self._hardware_epoch.identity
                    or identity != (self._tracker.instance_id, self._tracker.generation)):
                self._counts["epoch_discard"] += 1
                return
            self._store(self._mask_identities, _stamp_key(msg), identity, "mask_buffer_evicted")
            joined = self._take_newest_join()
        if joined is not None:
            self._process_joined(*joined)

    def _on_mask(self, msg):
        key = _stamp_key(msg)
        with self._lock:
            epoch = getattr(self, "_hardware_epoch", None)
            if epoch is not None and not epoch.accepts_stamp(msg.header.stamp):
                self._counts["epoch_discard"] += 1
                return
            self._note_camera_stamp("mask", key)
            self._counts["mask"] += 1
            self._join_stamps.note_mask(adapters.stamp_to_sec(msg.header.stamp))
            self._store(self._masks, key, msg, "mask_buffer_evicted")
            joined = self._take_newest_join()
            if joined is None:
                if key not in self._depths:
                    self._counts["mask_waiting_for_depth"] += 1
                    self._join_stamps.note_mask_waiting_for_depth()
                self._publish_stats()
                return
        self._process_joined(*joined)

    def _on_instance(self, msg):
        with self._lock:
            epoch = getattr(self, "_hardware_epoch", None)
            if epoch is not None and not epoch.accepts_stamp(msg.header.stamp):
                self._counts["epoch_discard"] += 1
                return
            self._note_camera_stamp("instance", _stamp_key(msg))
            self._counts["instance"] += 1
            self._store(
                self._instances, _stamp_key(msg), msg,
                "instance_buffer_evicted")
            if epoch is None:
                return
            joined = self._take_newest_join()
        if joined is not None:
            self._process_joined(*joined)

    def _clear_joins(self):
        self._depths.clear()
        self._masks.clear()
        self._instances.clear()
        if getattr(self, "_hardware_epoch", None) is not None:
            self._mask_identities.clear()

    def _note_camera_stamp(self, stream, key):
        if self._camera.observe(stream, _key_ns(key)):
            self._clear_joins()
            self._tracker.reset()
            self._last_depth_stamp = None
            self._counts["camera_epoch"] = self._camera.epoch

    def _on_current_box(self, msg):
        self._set_epoch(*parse_current_box_payload(msg.data))

    def _set_epoch(self, box_id, generation):
        with self._lock:
            if not self._tracker.set_epoch(generation, box_id):
                return
            self._clear_joins()
            self._counts["epoch_reset"] += 1
            self._join_stamps.note_epoch(generation, box_id)
            epoch_event = self._boundary.note_epoch(
                generation, box_id, self.get_clock().now().to_msg(),
                depth_stamp=self._last_depth_stamp)
            stamp = self._last_depth_stamp
            if stamp is None:
                stamp = self.get_clock().now().to_msg()
            self._publish_cargo(
                [], stamp, self._last_depth_frame, n_points=0)
            # Epoch resets are rare; publish immediately, not on the timer.
            self._publish_stats_now()
            self._emit_boundary(epoch_event)

    def _store(self, buffer_, key, msg, evict_counter):
        """Insert by exact (sec, nanosec) key at 15 entries / 1.0 second.

        Same-stamp replacement keeps occupancy flat; capacity evicts the
        oldest first; a one-second horizon on the newest primary camera
        stamp evicts stale entries by name.
        """
        buffer_[key] = msg
        if len(buffer_) > 1:
            newest = max(buffer_)
            cutoff = (newest[0] - 1, newest[1])
            stale = [k for k in buffer_ if k < cutoff]
            for k in stale:
                del buffer_[k]
                self._counts["depth_horizon_evicted"] += 1
        while len(buffer_) > self._buffer_maxlen:
            oldest = min(buffer_)
            del buffer_[oldest]
            self._counts[evict_counter] += 1
            if oldest == key:
                break

    def _lookup_rt(self, target, source, stamp):
        """TF at the acquisition stamp (PF-R3). Latest-TF fallback is
        forbidden: a missing historical transform is an explicit miss, so
        the frame is dropped rather than transformed with a pose the
        robot no longer holds. The retry is bounded by a *wall-clock*
        deadline: a tf2 sim-time timeout never expires when the
        simulation clock stalls, which wedged the join callback."""
        import time as _time
        if not target or not source:
            return None
        deadline = _time.monotonic() + 0.05
        while True:
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    target, source,
                    _stamp_to_tf_time(stamp),
                    rclpy.duration.Duration(seconds=0))
                break
            except TransformException:
                tf_msg = None
            if _time.monotonic() >= deadline:
                return None
            _time.sleep(0.01)
        t = tf_msg.transform.translation
        r = tf_msg.transform.rotation
        rot = rotation_from_xyzw(r.x, r.y, r.z, r.w)
        trans = (float(t.x), float(t.y), float(t.z))
        return rot, trans

    def _to_world(self, points_camera, camera_frame, stamp):
        rt = self._lookup_rt(self._world_frame, camera_frame, stamp)
        if rt is None:
            return None
        rot, trans = rt
        return transform_points(points_camera, rot, trans)

    def _to_camera(self, points_world, camera_frame, stamp):
        rt = self._lookup_rt(camera_frame, self._world_frame, stamp)
        if rt is None:
            return None
        rot, trans = rt
        return transform_points(points_world, rot, trans)

    def _publish_untracked_cloud(self, xyz, stamp, frame_id):
        """Publish the pre-tracker cloud. Counting happens before the fence."""
        if self._untracked_pub is None:
            return
        self._untracked_pub.publish(adapters.cloud_msg_from_points(
            xyz, stamp, frame_id or self._last_depth_frame))
        with self._lock:
            self._counts["untracked_publish_count"] += 1
            self._counts["untracked_point_count"] = int(xyz.shape[0])

    def _publish_cargo(self, points_xyz, stamp, frame_id, n_points=None,
                       source=None):
        # filter_depth already returns a contiguous float32 view into its
        # fixed-capacity buffer.  Preserve it through the normal measurement
        # path; promoting to float64 only for cloud_msg_from_points to convert
        # it straight back doubled allocation traffic.
        if isinstance(points_xyz, np.ndarray):
            xyz = points_xyz.reshape(-1, points_xyz.shape[-1])[:, :3]
        else:
            xyz = xyz_array(points_xyz)
        if self._cargo_voxel_size > 0.0 and xyz.shape[0]:
            xyz = voxel_downsample(xyz, self._cargo_voxel_size)
        n = int(xyz.shape[0] if n_points is None else n_points)
        self._cargo_pub.publish(adapters.cloud_msg_from_points(
            xyz, stamp, frame_id or self._last_depth_frame, source=source))
        with self._lock:
            self._join_stamps.note_join(
                adapters.stamp_to_sec(stamp), n)

    def _complete_join_keys(self):
        """Exact-stamp keys that have depth+mask, and instance after it appears.

        Stub segmenters never publish ``instance_mask``. Once the live
        YOLO backend has published one, cargo must wait for the matching
        instance map so points bind to that box.
        """
        keys = set(self._depths) & set(self._masks)
        if getattr(self, "_hardware_epoch", None) is not None:
            keys &= self._mask_identities.keys()
        if self._counts["instance"] > 0:
            keys &= set(self._instances)
        return keys

    def _take_join(self, key):
        """Pop a stamp-matched pair. Caller holds ``_lock``. None if incomplete."""
        if key not in self._complete_join_keys():
            return None
        if getattr(self, "_hardware_epoch", None) is not None:
            self._mask_identities.pop(key, None)
        self._counts["joined"] += 1
        # Snapshot the epoch before numpy runs outside this lock. A
        # current_box reset during that work then shows up as a
        # generation change on the committed join.
        acquire = {
            "generation": int(self._tracker.generation),
            "instance_id": str(self._tracker.instance_id),
            "source": str(self._tracker.source),
        }
        return (
            self._depths.pop(key),
            self._masks.pop(key),
            self._instances.pop(key, None),
            self._filter,
            acquire,
        )

    def _take_newest_join(self):
        """Process the newest exact-stamp pair; retire only older entries.

        Exclusive-group callbacks queue FIFO. Processing every join in
        that queue stalled cargo (the g1-era clear-all mitigation), but
        clearing the buffers also destroyed half-pairs of FUTURE stamps
        (mask S+1 buffered while depth S joins), which capped the exact
        join ratio ~0.88 (PF-R9 g2 D4). Entries strictly older than the
        joined key are obsolete and retired by name; newer half-pairs
        survive to complete on their partner's arrival.
        """
        keys = self._complete_join_keys()
        if not keys:
            return None
        key = max(keys)
        # A mask that completes only an old depth publishes cargo after the
        # detector's 1 s raw-depth horizon has dropped that stamp.
        newest_depth = max(self._depths)
        if _key_ns(newest_depth) - _key_ns(key) > self._max_join_lag_ns:
            self._depths.pop(key, None)
            self._masks.pop(key, None)
            self._instances.pop(key, None)
            if getattr(self, "_hardware_epoch", None) is not None:
                self._mask_identities.pop(key, None)
            self._retire_older_than(key)
            self._counts["stale_join_lag_dropped"] += 1
            self._warn_throttled(
                "semantic_point_filter: dropped join %.0f ms behind newest depth"
                % ((_key_ns(newest_depth) - _key_ns(key)) / 1e6))
            return None
        joined = self._take_join(key)
        self._retire_older_than(key)
        return joined

    def _retire_older_than(self, key):
        """Drop buffered entries strictly older than a joined stamp."""
        stale_depth = [k for k in self._depths if k < key]
        stale_mask = [k for k in self._masks if k < key]
        stale_instance = [k for k in self._instances if k < key]
        if getattr(self, "_hardware_epoch", None) is not None:
            for old in [k for k in self._mask_identities if k < key]:
                del self._mask_identities[old]
        for k in stale_depth:
            del self._depths[k]
        for k in stale_mask:
            del self._masks[k]
        for k in stale_instance:
            del self._instances[k]
        self._counts["stale_depth_dropped"] += len(stale_depth)
        self._counts["stale_mask_dropped"] += len(stale_mask)
        self._counts["stale_instance_dropped"] += len(stale_instance)
        self._join_stamps.note_stale_drop(
            len(stale_depth) + len(stale_mask) + len(stale_instance))

    def _process_joined(self, depth_msg, mask_msg, instance_msg, filt,
                        acquire=None):
        """Decode + numpy off the lock so current_box can reset the epoch."""
        start = time.monotonic()
        label_map = adapters.image_array_from_msg(mask_msg)
        after_mask = time.monotonic()
        if label_map is None:
            with self._lock:
                self._last_stage_ms = {
                    "mask_decode_ms": (after_mask - start) * 1000.0,
                    "process_total_ms": (after_mask - start) * 1000.0,
                }
                self._counts["mask_decode_fail"] += 1
                self._warn_throttled(
                    "dropping mask with encoding %s" % mask_msg.encoding)
                self._publish_stats()
            return
        depth = adapters.depth_array_from_msg(depth_msg)
        after_cloud = time.monotonic()
        if depth is None:
            with self._lock:
                self._last_stage_ms = {
                    "mask_decode_ms": (after_mask - start) * 1000.0,
                    "depth_decode_ms": (after_cloud - after_mask) * 1000.0,
                    "process_total_ms": (after_cloud - start) * 1000.0,
                }
                self._counts["depth_decode_fail"] += 1
                self._warn_throttled("dropping depth with unsupported layout")
                self._publish_stats()
            return
        if filt is None:
            with self._lock:
                self._counts["no_intrinsics"] += 1
                self._warn_throttled("no camera_info yet; dropping joined pair")
                self._publish_stats()
            return

        instance_map = None
        if instance_msg is not None:
            instance_map = adapters.mono16_array_from_msg(instance_msg)
        cargo, obstacle = filt.filter_depth(
            depth, label_map, instance_map, pixel_stride=self._pixel_stride)
        after_filter = time.monotonic()

        stamp = depth_msg.header.stamp
        frame_id = depth_msg.header.frame_id or self._last_depth_frame
        mask_nonzero = int(np.count_nonzero(label_map))
        instance_nonzero = (
            None if instance_map is None
            else int(np.count_nonzero(instance_map)))
        untracked_cloud = untracked_xyz(
            cargo, obstacle, self._untracked_include_obstacle)
        untracked_points = int(untracked_cloud.shape[0])
        camera_pts = cargo
        world_pts = None
        tf_miss = False
        before_tf = time.monotonic()
        if camera_pts.shape[0]:
            world_pts = self._to_world(camera_pts, frame_id, stamp)
            tf_miss = world_pts is None
        after_tf = time.monotonic()
        yolo_instance_id = int(
            (filt.last_stats or {}).get("cargo_instance_id") or 0)

        boundary_event = None
        acquired = acquire or {}
        discarded = False
        with self._lock:
            self._counts["processed"] += 1
            self._last_depth_stamp = stamp
            self._last_depth_frame = frame_id
            pre_source = str(self._tracker.source)
            tracked_before = int(self._tracker.n_points)
            live_generation = int(self._tracker.generation)
            live_instance = str(self._tracker.instance_id)
            if not epochs_match(
                    acquired.get("generation", 0),
                    acquired.get("instance_id", ""),
                    live_generation, live_instance):
                # Numpy ran outside the lock. The box changed; drop this
                # join instead of committing it under the new identity.
                discarded = True
                self._counts["epoch_discard"] += 1
                source = "discarded_epoch"
                frozen_empty = False
                tracked = None
                after_track = time.monotonic()
            elif camera_pts.shape[0] and tf_miss:
                self._counts["tf_miss"] += 1
                source = self._tracker.note_tf_miss(
                    adapters.stamp_to_sec(stamp))
            elif camera_pts.shape[0]:
                source = self._tracker.observe(
                    adapters.stamp_to_sec(stamp), world_pts,
                    yolo_instance_id=yolo_instance_id)
            else:
                source = self._tracker.observe(
                    adapters.stamp_to_sec(stamp), camera_pts,
                    yolo_instance_id=yolo_instance_id)
            if not discarded:
                frozen_empty = (
                    self._tracker.generation > 0
                    and not self._tracker.instance_id)
                tracked = self._tracker.points_world
                # Only hold/reject paths use the tracked world cloud after the
                # lock is released.  Copying it on every accepted measurement was
                # an otherwise-unused variable-size allocation.
                if source != SOURCE_MEASURE and tracked is not None:
                    tracked = tracked.copy()
                elif source == SOURCE_MEASURE:
                    tracked = None
                after_track = time.monotonic()
            boundary_event = self._boundary.note_join(
                depth_stamp=stamp,
                mask_stamp=mask_msg.header.stamp,
                instance_stamp=(
                    None if instance_msg is None else instance_msg.header.stamp),
                mask_nonzero=mask_nonzero,
                instance_nonzero=instance_nonzero,
                cargo_instance_id=yolo_instance_id,
                untracked_points=untracked_points,
                measured_points=int(camera_pts.shape[0]),
                tracked_points_before=tracked_before,
                tracked_points=int(self._tracker.n_points),
                pre_source=pre_source,
                post_source=source,
                acquire_generation=acquired.get("generation", 0),
                acquire_instance_id=acquired.get("instance_id", ""),
                commit_generation=int(self._tracker.generation),
                commit_instance_id=str(self._tracker.instance_id),
            )

        if boundary_event is not None:
            self._emit_boundary(boundary_event)

        before_publish = time.monotonic()
        if discarded:
            pass
        elif source == SOURCE_MEASURE:
            self._publish_untracked_cloud(untracked_cloud, stamp, frame_id)
            self._publish_cargo(
                camera_pts, stamp, frame_id, source=source)
        elif frozen_empty or (source == SOURCE_EMPTY and camera_pts.shape[0] == 0):
            self._publish_untracked_cloud(untracked_cloud, stamp, frame_id)
            self._publish_cargo([], stamp, frame_id, n_points=0, source=source)
        elif source == SOURCE_EMPTY and camera_pts.shape[0]:
            self._publish_untracked_cloud(untracked_cloud, stamp, frame_id)
            self._publish_cargo(camera_pts, stamp, frame_id, source=source)
        else:
            self._publish_untracked_cloud(untracked_cloud, stamp, frame_id)
            cam = (
                self._to_camera(tracked, frame_id, stamp)
                if tracked is not None else None)
            if cam is not None:
                self._publish_cargo(cam, stamp, frame_id, source=source)
            elif tracked is not None and len(tracked):
                self._publish_cargo(
                    tracked, stamp, self._world_frame, source=source)
            else:
                self._publish_cargo(
                    [], stamp, frame_id, n_points=0, source=source)

        if (not discarded and obstacle is not None and len(obstacle)
                and self._has_obstacle_subscribers()):
            self._obstacle_pub.publish(adapters.cloud_msg_from_points(
                obstacle, stamp, frame_id))
            with self._lock:
                self._counts["obstacle_publish_count"] += 1
        elif obstacle is not None and len(obstacle):
            with self._lock:
                self._counts["obstacle_publish_skipped"] += 1
        after_publish = time.monotonic()
        with self._lock:
            self._last_stage_ms = {
                "mask_decode_ms": (after_mask - start) * 1000.0,
                "depth_decode_ms": (after_cloud - after_mask) * 1000.0,
                "filter_ms": (after_filter - after_cloud) * 1000.0,
                "to_world_ms": (after_tf - before_tf) * 1000.0,
                "tracker_ms": (after_track - after_tf) * 1000.0,
                "publish_ms": (after_publish - before_publish) * 1000.0,
                "process_total_ms": (after_publish - start) * 1000.0,
                "input_points": int(depth.shape[0]),
                "cargo_points": int(camera_pts.shape[0]),
                "obstacle_points": int(len(obstacle) if obstacle is not None else 0),
            }
            self._publish_stats()

    def _publish_stats(self):
        """Mark stats dirty; the timer serializes (PF-R9 B5 throttle).

        _publish_stats used to run json.dumps(sort_keys=True) on a nested
        dict on EVERY cloud/mask callback (~60-70 Hz) inside the same
        exclusive callback group as the join; now the timer publishes at
        stats_publish_hz (0 keeps the legacy per-call behaviour, used by
        unit tests that assert per-event records).
        """
        if self._stats_publish_interval_sec <= 0.0:
            self._publish_stats_now()
            return
        self._stats_dirty = True

    def _publish_stats_now(self):
        record = dict(self._filter.last_stats) if self._filter is not None else {}
        record.update(self._counts)
        record.update(self._join_stamps.as_dict())
        record.update(self._tracker.as_dict())
        record["buffer_maxlen"] = int(self._buffer_maxlen)
        record["cargo_voxel_size"] = float(self._cargo_voxel_size)
        record["publish_untracked_cargo"] = bool(self._publish_untracked_cargo)
        record["untracked_include_obstacle"] = bool(
            self._untracked_include_obstacle)
        record["buffer_occupancy"] = {
            "depth": len(self._depths),
            "mask": len(self._masks),
            "instance": len(self._instances),
            "exact_join_candidates": len(self._complete_join_keys()),
        }
        record["stage_ms"] = dict(self._last_stage_ms)
        now_sec = adapters.stamp_to_sec(self.get_clock().now().to_msg())
        if self._last_depth_stamp is not None:
            last = adapters.stamp_to_sec(self._last_depth_stamp)
            record["executor_lag_sec"] = float(now_sec) - float(last)
        else:
            record["executor_lag_sec"] = None
        record["epoch_stamp"] = self._boundary.epoch_stamp
        record["epoch_generation"] = int(self._boundary.epoch_generation)
        record["join_trace_tail"] = self._boundary.snapshot()[-4:]
        self._stats_pub.publish(String(data=json.dumps(record, sort_keys=True)))

    def _emit_boundary(self, event):
        try:
            self._trace_pub.publish(String(
                data=json.dumps(event, sort_keys=True)))
        except Exception as exc:  # noqa: BLE001 - trace must not stop the join
            self._warn_throttled("join_trace publish failed: %s" % exc)

    def _has_obstacle_subscribers(self):
        try:
            return self._obstacle_pub.get_subscription_count() > 0
        except AttributeError:
            return True

    def _warn_throttled(self, text):
        now = self.get_clock().now().nanoseconds
        last = getattr(self, "_warn_ns", 0)
        if now - last > 5e9:
            self.get_logger().warning(text)
            self._warn_ns = now


    def shutdown_tf(self):
        listener = getattr(self, "_tf_listener", None)
        executor = getattr(listener, "executor", None) if listener else None
        if executor is not None:
            executor.shutdown()
            thread = getattr(listener, "dedicated_listener_thread", None)
            if thread is not None:
                thread.join(timeout=2.0)
        tf_node = getattr(self, "_tf_node", None)
        if tf_node is not None:
            tf_node.destroy_node()
            self._tf_node = None



def main(argv=None):
    from luggage_perception.standalone_runtime import perception_runtime

    with perception_runtime(argv) as spin:
        node = SemanticPointFilterNode()
        # Two exclusive groups (sensors + current_box) plus spare; do not default
        # to cpu_count, which previously exploded the join callback pileup.
        executor = MultiThreadedExecutor(num_threads=4)
        node._trim_stop = _start_malloc_trim_timer()
        try:
            spin(node, executor)
        finally:
            if node._trim_stop is not None:
                node._trim_stop.set()
            node.shutdown_tf()
            node.destroy_node()


if __name__ == "__main__":
    main()
