"""ROS boundary for a single acquisition. Only the final worker updates geometry."""

import os
import time

import numpy as np
import rclpy
import tf2_ros

from . import ros_message_adapters as adapters
from .box_top_output import TopAcquisition
from .detection_frame_join import empty_cargo_pca_fields, pca_fields_from_failure, stamp_key
from .dynamic_top_surface import estimate_dynamic_top_surface
from .instance_depth_component import isolate_depth_component
from .platform_free_pipeline import GATE_SUPPORT_REASONS


def _lookup_transform_matrix(tf_buffer, source_frame, target_frame, stamp,
                             wall_timeout_sec=0.5, poll_sec=0.02):
    """Acquisition-stamp 4x4 transform (plain numbers for the algorithms).

    Same zero-timeout lookup with a *wall-clock* retry deadline as
    :func:`_transform_points_to_world` — no latest-TF fallback: a missing
    or stale transform fails closed upstream.
    """
    deadline = time.monotonic() + float(wall_timeout_sec)
    tf_msg = None
    err = None
    while True:
        try:
            tf_msg = tf_buffer.lookup_transform(
                target_frame, source_frame, stamp,
                rclpy.duration.Duration(seconds=0))
            break
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            err = str(exc)
            exc.__traceback__ = None
        if time.monotonic() >= deadline:
            break
        time.sleep(poll_sec)
    if tf_msg is None:
        return None, err
    t = tf_msg.transform.translation
    r = tf_msg.transform.rotation
    qx, qy, qz, qw = r.x, r.y, r.z, r.w
    rot = np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ])
    mat = np.eye(4)
    mat[:3, :3] = rot
    mat[0, 3], mat[1, 3], mat[2, 3] = t.x, t.y, t.z
    return mat, None


def _transform_points_to_world(tf_buffer, points, source_frame, target_frame,
                               stamp, wall_timeout_sec=0.5,
                               poll_sec=0.02, out_buffer=None):
    """Reuse the exact-stamp lookup and the worker-owned scratch array."""
    matrix, error = _lookup_transform_matrix(
        tf_buffer, source_frame, target_frame, stamp, wall_timeout_sec, poll_sec)
    if matrix is None:
        return None, error
    rot, trans = matrix[:3, :3], matrix[:3, 3]
    if out_buffer is not None:
        n = int(points.shape[0])
        if (out_buffer.ndim != 2 or out_buffer.shape[1] != 3
                or out_buffer.shape[0] < n
                or out_buffer.dtype != np.result_type(points, rot)):
            out_buffer = None
    if out_buffer is not None:
        out_view = out_buffer[:n]
        np.dot(points, rot.T, out=out_view)
        out_view += trans
        return out_view, None
    return points.dot(rot.T) + trans, None


def instance_mask(message):
    if message is None:
        return None
    arr = adapters.mono16_array_from_msg(message)
    if arr is None:
        return None
    nonzero = arr[arr > 0]
    if not nonzero.size:
        return None
    return arr == int(np.bincount(nonzero.ravel()).argmax())


class DetectorMeasurement:
    """Node adapter. All pixels are supplied by the immutable inputs argument."""

    def _select_instance_bbox(self, yolo_msg):
        """Deterministic instance ROI: highest confidence, then area."""
        best_key = None
        best_bbox = None
        for det in yolo_msg.detections:
            x0, y0, x1, y1 = (int(v) for v in det.bbox)
            area = max(0, x1 - x0) * max(0, y1 - y0)
            key = (float(det.confidence), area)
            if best_key is None or key > best_key:
                best_key = key
                best_bbox = (x0, y0, x1, y1)
        return best_bbox

    def _prepare_top(self, inputs, timing):
        yolo_msg = inputs.yolo
        stamp = inputs.cloud.header.stamp
        stamp_time = rclpy.time.Time.from_msg(stamp)
        cloud_stamp_sec = adapters.stamp_to_sec(stamp)
        if not yolo_msg.detections:
            return "DETECT_DYNAMIC_TOP_NO_INSTANCE"
        depth_msg, intr = inputs.depth, inputs.intrinsics
        if depth_msg is None or intr is None:
            return "DETECT_DYNAMIC_TOP_INPUT_STAMP_MISS"
        depth = adapters.depth_array_from_msg(depth_msg)
        if depth is None:
            return "DETECT_DYNAMIC_TOP_INPUT_STAMP_MISS"
        preview = getattr(self, "_preview", None)
        if preview:
            try:
                depth = preview.image(depth, intr, depth_msg.header.frame_id)
            except ValueError as error:
                return str(error)
        mask = instance_mask(inputs.mask)
        if self._use_instance_mask and mask is None:
            return "DETECT_INSTANCE_MASK_MISSING"
        if mask is not None and (mask.shape != depth.shape or
                                 inputs.mask.header.frame_id != depth_msg.header.frame_id):
            return "DETECT_ACQUISITION_MISMATCH"
        bbox = self._select_instance_bbox(yolo_msg)
        component = isolate_depth_component(
            depth, bbox=bbox, mask=mask, config=self._component_config)
        if not component.ok:
            return "DETECT_" + component.reason
        mat4, tf_err = _lookup_transform_matrix(
            self._tf_buffer, depth_msg.header.frame_id,
            self._world_frame, stamp_time)
        if mat4 is None:
            timing["top_tf_error"] = str(tf_err)
            return "DETECT_TF_FAILED"
        if mask is not None:
            instance_region = mask
        else:
            x0, y0, x1, y1 = bbox
            instance_region = np.zeros(depth.shape, dtype=bool)
            instance_region[max(0, y0):max(0, y1),
                            max(0, x0):max(0, x1)] = True
        if preview:
            mat4 = mat4 @ preview.delta
        result = estimate_dynamic_top_surface(
            depth, component.mask, intr, mat4,
            stamp=cloud_stamp_sec, frame=self._world_frame,
            instance_region=instance_region, config=self._dynamic_config,
            timing=timing)
        if result.reason != "ok":
            timing["plane_detail"] = self._dynamic_plane_detail(result)
            self._warn_throttled(
                "luggage_detector: %s: %s"
                % (result.reason, timing["plane_detail"]))
            return result.reason
        rgb = inputs.rgb if self._publish_observed_suction_domain else None
        return TopAcquisition(result, depth, depth_msg, intr, mat4, instance_region,
                              mask is not None, bbox, rgb)

    def _estimate_dynamic_top(self, cloud_msg, yolo_msg, stamp_time, cloud_stamp_sec,
                              prepared=None, *, inputs=None):
        """The direct recorded-frame entry freezes exactly the same inputs."""
        _t0 = time.monotonic()
        if prepared is None:
            if inputs is None:
                inputs = self._snapshot(yolo_msg, cloud_msg)
                acquisition = self._prepare_top(inputs, self._timing)
            else:
                acquisition = self._prepare_and_publish(inputs, self._timing)
                if acquisition is None:
                    return "DETECT_STALE_ACQUISITION", None
        else:
            acquisition = prepared.acquisition
            self._timing.update(prepared.timing)
        if "top_tf_error" in self._timing:
            self._note_tf_failure(self._timing["top_tf_error"])
        self._last_plane_detail = self._timing.get("plane_detail", "")
        if isinstance(acquisition, str):
            return acquisition, None
        result, depth, depth_msg = acquisition.top, acquisition.depth, acquisition.depth_msg
        intr, mat4 = acquisition.intrinsics, acquisition.transform
        instance_region, bbox, rgb = acquisition.region, acquisition.bbox, acquisition.rgb
        key = stamp_key(cloud_msg.header.stamp)
        association_inputs, association_reason = None, 'PICKUP_ASSOCIATION_NOT_CAPTURED'
        if getattr(self, '_publish_observed_suction_domain', False):
            from luggage_perception.ros_pickup_association import association_inputs_from_detection
            association_inputs, association_reason = association_inputs_from_detection(
                yolo_msg, rgb,
                stamp_ns=int(depth_msg.header.stamp.sec)*10**9+int(depth_msg.header.stamp.nanosec),
                optical_frame_id=depth_msg.header.frame_id, image_shape=depth.shape, selected_bbox=bbox)
        self._suction_evaluator.update(
            depth, intr, mat4, result, instance_region=instance_region,
            stamp=cloud_stamp_sec, frame_id=self._world_frame,
            instance_id=str(getattr(yolo_msg, "instance_id", "") or ""),
            generation=int(getattr(yolo_msg, "generation", 0) or 0),
            timing=self._timing,
            capture_observed_domain=getattr(self, '_publish_observed_suction_domain', False),
            acquisition_stamp_ns=int(depth_msg.header.stamp.sec)*10**9+int(depth_msg.header.stamp.nanosec),
            optical_frame_id=depth_msg.header.frame_id,
            region_source='instance_mask' if acquisition.from_mask else 'detection_bbox',
            association_inputs=association_inputs, association_reason=association_reason)
        suction = self._suction_evaluator.copy_output()
        capture_root = os.environ.get('ELFIN_SUCTION_INPUT_CAPTURE', '').strip()
        if capture_root:
            try:
                from luggage_perception.suction_input_capture import SuctionInputCapture
                if not hasattr(self, '_suction_input_capture'):
                    self._suction_input_capture = SuctionInputCapture.from_environment(capture_root)
                self._suction_input_capture.stage(
                    depth, intr, mat4, result, instance_region,
                    self._suction_evaluator.contact_model, suction,
                    stamp_ns=int(key[0])*1000000000+int(key[1]))
            except Exception as error:
                self._warn_throttled('suction input capture failed: %s' % error)
        self._last_plane_detail = ""
        self._timing["suction_mode"] = "validated_footprint"
        elapsed = (time.monotonic() - _t0) * 1000.0
        self._timing["dynamic_top_ms"] = elapsed + self._timing.get("top_prepare_ms", 0.)
        return result, suction

    def _support_scratch(self, depth_image):
        """Fixed-capacity buffers for the support deprojection (PF-R10).

        One (capacity, 3) float32 points buffer and one float64 world
        buffer per source resolution. The returned view's lifetime is
        one joined observation. The estimate worker runs a single fit
        at a time, and the lock covers buffer allocation, so one pair
        per resolution is safe.
        """
        shape = tuple(np.asarray(depth_image).shape)
        with self._scratch_lock:
            pair = self._scratch_buffers.get(shape)
            if pair is None:
                rows = -(-shape[0] // max(1, int(self._support_stride)))
                cols = -(-shape[1] // max(1, int(self._support_stride)))
                capacity = int(rows) * int(cols)
                pair = (
                    np.empty((capacity, 3), np.float32),
                    np.empty((capacity, 3), np.float64),
                )
                self._scratch_buffers[shape] = pair
            return pair

    def _support_points(self, inputs):
        """Decode only the parked depth. Capture a reason even on early return."""
        from .depth_deprojection import deproject_stride
        start = time.monotonic()
        msg, intr = inputs.depth, inputs.intrinsics

        def finish(status, points=None, error=None):
            with self._frame_lock:
                self._inputs.counts["raw_lookup_" + status] += 1
                self._last_raw_lookup = dict(
                    raw_lookup_key=list(inputs.key), raw_lookup_attempts=1,
                    raw_lookup_status=status, raw_buffer_len=len(self._inputs),
                    raw_buffer_maxlen=self._inputs.capacity,
                    raw_lookup_wait_ms=(time.monotonic() - start) * 1000.)
                if error:
                    self._last_raw_lookup["tf_error"] = error
            return points

        if msg is None:
            return finish("miss")
        depth = adapters.depth_array_from_msg(msg)
        if depth is None:
            return finish("decode_fail")
        if intr is None:
            return finish("no_intrinsics")
        if self._preview:
            labels = inputs.labels
            if (labels is None or labels.encoding != "mono8"
                    or labels.header.frame_id != msg.header.frame_id
                    or (labels.height, labels.width) != depth.shape
                    or labels.step < labels.width or len(labels.data) < labels.height * labels.step):
                return finish("PICKUP_FLOOR_MASK_MISMATCH")
            raster = np.frombuffer(labels.data, np.uint8, count=labels.height * labels.step)
            depth = self._preview.support_depth(depth, raster.reshape(labels.height, -1)[:, :labels.width])
        pts_buf, world_buf = self._support_scratch(depth)
        pts, _ = deproject_stride(depth, intr, stride=self._support_stride, out=pts_buf)
        if not len(pts):
            return finish("empty")
        source = msg.header.frame_id
        if self._preview:
            pts = self._preview.points(pts, source, intr)
        points, error = _transform_points_to_world(
            self._tf_buffer, pts, source, self._world_frame,
            rclpy.time.Time.from_msg(msg.header.stamp), out_buffer=world_buf)
        if points is None:
            self._note_tf_failure(error)
            self._warn_throttled("luggage_detector: DETECT_TF_FAILED: %s" % error)
            return finish("tf_fail", error=error)
        return finish("hit", points)

    def _note_tf_failure(self, err):
        """Keep DETECT_TF_FAILED as the reason code; retain the tf2 text."""
        self._last_tf_error = str(err or "")

    def _pca_source_label(self, n_points, cloud_msg):
        """Source of this cloud. ``stats_json`` is not a source.

        The filter writes ``cargo_source`` on the cloud at the acquisition
        stamp. A missing field fails closed as ``source_unmatched`` so a
        rate-limited stats snapshot cannot relabel the frame.
        """
        found = adapters.source_from_cloud_msg(cloud_msg)
        return adapters.label_cloud_source(n_points, found)

    def _support_fields(self, result):
        """Map a PipelineResult onto DetectionFrame support diagnostics."""
        support = result.support
        if support is None:
            gate = result.support_gate or "no_top"
            fields = {
                "support_valid": False,
                "support_reason": GATE_SUPPORT_REASONS.get(
                    gate, "DETECT_SUPPORT_UNOBSERVABLE"),
                "support_gate": gate,
                "support_z": float("nan"),
                "support_confidence": 0.0,
                "support_residual": float("nan"),
                "support_side_coverage": 0.0,
                "support_inliers": 0,
            }
        else:
            fields = {
                "support_valid": bool(support.reason == "ok"),
                "support_reason": str(support.reason),
                "support_gate": result.support_gate,
                "support_z": float(support.support_z),
                "support_confidence": float(support.confidence),
                "support_residual": float(support.residual),
                "support_side_coverage": float(support.side_coverage),
                "support_inliers": int(support.inlier_count),
            }
        fields["support_sample_admitted"] = bool(
            result.support_sample_admitted)
        fields["support_window_count"] = int(result.support_window_count)
        fields["support_window_size"] = int(result.support_window_size)
        fields["support_history_instance_id"] = str(self._box_id or "")
        fields["support_history_generation"] = int(self._box_generation or 0)
        return fields

    def _measure(self, inputs, prepared):
        """TF and suction run outside the session lock. Admission is atomic."""
        cloud_msg, yolo_msg = inputs.cloud, inputs.yolo
        stamp = cloud_msg.header.stamp
        frame = cloud_msg.header.frame_id
        stamp_time = rclpy.time.Time.from_msg(stamp)
        self._timing = {}
        self._last_suction_eval = None
        self._last_tf_error = ""
        _t0 = time.monotonic()
        pts_camera = adapters.cloud_points_from_msg(cloud_msg)
        if pts_camera is None:
            return (pca_fields_from_failure(
                "DETECT_CLOUD_DECODE_FAILED", 0, "empty"),
                None, self._support_fields_empty())
        pts_camera = pts_camera[np.isfinite(pts_camera).all(axis=1)]
        self._timing["read_ms"] = (time.monotonic() - _t0) * 1000.0
        n_points = int(len(pts_camera))
        source = self._pca_source_label(n_points, cloud_msg)
        from luggage_perception.semantic_segmenter import (
            observation_source_for_detections)
        source = observation_source_for_detections(
            getattr(yolo_msg, "detections", None), source)
        if n_points <= 0:
            return (empty_cargo_pca_fields(0), None,
                    self._support_fields_empty())
        if n_points < self._min_points:
            return (pca_fields_from_failure(
                "DETECT_TOO_FEW_POINTS", n_points, source),
                None, self._support_fields_empty())

        _t0 = time.monotonic()
        source_frame = self._cloud_data_frame or frame
        preview = getattr(self, "_preview", None)
        if preview:
            pts_camera = preview.points(pts_camera, source_frame)
        pts_world, tf_err = _transform_points_to_world(
            self._tf_buffer, pts_camera, source_frame,
            self._world_frame, stamp_time,
        )
        if pts_world is None:
            self._note_tf_failure(tf_err)
            return (pca_fields_from_failure(
                "DETECT_TF_FAILED", n_points, source),
                None, self._support_fields_empty())
        self._timing["tf_ms"] = (time.monotonic() - _t0) * 1000.0
        centroid = tuple(float(v) for v in pts_world.mean(axis=0))

        raw_world = self._support_points(inputs)
        geometry_ok, geometry_gate_reason = inputs.geometry
        cloud_stamp_sec = float(adapters.stamp_to_sec(stamp))
        dynamic_top = None
        if self._top_surface_mode == "dynamic":
            # ST-1: fail-closed dynamic estimation; never falls back to
            # the legacy top when the dynamic path rejects.
            dynamic_top, suction_eval = self._estimate_dynamic_top(
                cloud_msg, yolo_msg, stamp_time, cloud_stamp_sec, prepared, inputs=inputs)
            if not self._current(inputs):
                return None
            self._last_suction_eval = suction_eval
            if isinstance(dynamic_top, str):
                return (pca_fields_from_failure(
                    dynamic_top, n_points, source, centroid),
                    None, self._support_fields_empty())
        _t0 = time.monotonic()
        pickup_support = None
        if preview:
            base, _ = _lookup_transform_matrix(
                self._tf_buffer, self._world_frame, "elfin_base_link", stamp_time)
            container, _ = _lookup_transform_matrix(
                self._tf_buffer, self._world_frame, "container_link", stamp_time)
            pickup_support = preview.measurement(
                adapters.stamp_key_ns(stamp), str(yolo_msg.instance_id),
                int(yolo_msg.generation), inputs.epoch, base, container)
        with self._frame_lock:
            if not self._current(inputs):
                return None
            result = self._pipeline.update(
                pts_world, raw_world,
                source=source,
                geometry_ok=geometry_ok,
                geometry_gate_reason=geometry_gate_reason or None,
                platform_z=self._platform_z,
                stamp_sec=cloud_stamp_sec,
                cargo_segmented=self._use_semantic,
                top_surface=dynamic_top, pickup_support=pickup_support)
            self._timing["geometry_ms"] = (time.monotonic() - _t0) * 1000.0
            self._timing["pipeline"] = dict(result.timing)
            from luggage_perception.detector_support_capture import DetectorSupportCapture
            if not hasattr(self, '_support_capture'):
                self._support_capture = DetectorSupportCapture()
            self._support_capture.record(
                identity=(str(self._box_id), int(self._box_generation)),
                stamp_ns=int(stamp.sec)*1_000_000_000+int(stamp.nanosec),
                cargo=pts_world, raw=raw_world, pipeline=self._pipeline,
                result=result, source=source, warn=self._warn_throttled)
            support_fields = self._support_fields(result)
            if preview and preview.invalid:
                self._invalidate_observations(result.support_gate)
                return None

            if not result.top_valid:
                return (pca_fields_from_failure(
                    result.top_reason, n_points, source, centroid),
                    None, support_fields)
            top = result.box.top
            if float(top.confidence) < self._min_confidence:
                fields = pca_fields_from_failure(
                    "DETECT_LOW_CONFIDENCE", n_points, source,
                    (float(top.center_xy[0]), float(top.center_xy[1]),
                     float(top.top_z)))
                fields["pca_confidence"] = float(top.confidence)
                return fields, None, support_fields
            fields = {
                "pca_valid": True,
                "pca_reason": "ok",
                "pca_source": source,
                "pca_confidence": float(top.confidence),
                "n_cargo_points": n_points,
                "centroid": centroid,
            }
            detected = self._detected_from_result(result, cloud_msg, float(top.confidence))
            if detected is None:
                return (pca_fields_from_failure(
                    self._last_declared_size_reason, n_points, source, centroid),
                    None, support_fields)
            return fields, detected, support_fields

    def _support_fields_empty(self):
        count = 0
        size = 5
        try:
            count, size = self._pipeline.support_history_status()
        except Exception:
            pass
        return {
            "support_valid": False,
            "support_reason": "DETECT_SUPPORT_UNOBSERVABLE",
            "support_gate": "no_top",
            "support_z": float("nan"),
            "support_confidence": 0.0,
            "support_residual": float("nan"),
            "support_side_coverage": 0.0,
            "support_inliers": 0,
            "support_sample_admitted": False,
            "support_window_count": count,
            "support_window_size": size,
            "support_history_instance_id": str(self._box_id or ""),
            "support_history_generation": int(self._box_generation or 0),
        }
