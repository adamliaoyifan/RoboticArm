"""ROS acquisition callbacks and session transitions for LuggageDetector."""

import time

from . import ros_message_adapters as adapters
from .cargo_instance_tracker import parse_current_box_payload
from .detection_frame_join import stamp_key
from .pickup_view_association import BufferedPickupRgb
from .ros_detector_workers import retain_measured_estimate


class DetectorSession:
    """Serialize input, reset and publication. Never wait for a worker here."""

    def _retain_measured_estimate(self, pending, incoming):
        return retain_measured_estimate(
            pending, incoming, identity=(self._box_generation, self._box_id),
            now_ns=self.get_clock().now().nanoseconds, max_age=self._cloud_max_age)

    def _invalidate_observations(self, reason=None):
        """Revoke pending, published and retained views. Keep consumers alive."""
        self._session += 1
        self._workers.clear()
        self._inputs.clear()
        self._frame_window.clear()
        self._support_gate_by_key.clear()
        self._watermark = None
        self._auth_reads.clear()
        self._last_selected_stamp_ns = self._last_selected_stamp = None
        self._last_cloud_stamp_sec = self._last_cloud_age_sec = None
        self._last_suction_eval = self._filter_stats = None
        self._last_plane_detail = ""
        self._status["payload"] = None
        if hasattr(self, "_body_geometry_window"):
            self._body_geometry_window.reset()
        if self._directed_suction_service:
            self._directed_suction_service.replace_context(None)
            self._frozen_suction_service.store.revoke_all()
        if self._observations:
            if reason:
                self._observations.invalidate(reason)
            else:
                self._observations.expire()

    def _reset_camera(self):
        self._invalidate_observations("OBSERVATION_EPOCH_CHANGED")
        self._pipeline.reset()
        if self._preview:
            self._preview.reset_camera()
        with self._view_lock:
            self._latest_rgb = None
        self._inputs.counts["camera_epoch"] = self._camera.epoch

    def _on_current_box(self, msg):
        box_id, generation = parse_current_box_payload(msg.data)
        with self._frame_lock:
            epoch_changed = generation != self._box_generation
            self._box_epoch_seen = True
            if not epoch_changed and box_id == self._box_id:
                return
            self._box_id, self._box_generation = box_id, generation
            self._invalidate_observations()
            if self._declared_size:
                self._declared_size.on_identity_change()
            # Station support survives a box change. Its receipts do not.
            self._pipeline.epoch_carry()
            if self._preview:
                self._preview.clear_receipts()
            with self._view_lock:
                changed = self._view_wait.note_box_id(box_id, self._latest_rgb)
        if epoch_changed and self._gc_on_epoch:
            # Spawn bursts pin arrays via traceback cycles (see
            # _maybe_gc_timer): collect here, at the START of the burst,
            # and again just after it, while the freed chunks are still
            # hot for reuse by the next burst. The stall that raises the
            # tf2 exceptions comes ~0.3-0.8 s after the epoch arrives.
            self._gc_on_epoch()
            self._gc_post_epoch_deadline = time.monotonic() + 0.9
        if changed and box_id:
            self.get_logger().info(
                "luggage_detector: waiting for suitcase RGB update (%s)"
                % box_id)

    def _observe(self, stream, msg):
        if self._pickup_evidence:
            self._pickup_evidence.note(stream, msg)
        if self._camera.observe(stream, adapters.stamp_key_ns(msg.header.stamp)):
            self._reset_camera()
        return stamp_key(msg.header.stamp)

    def _snapshot(self, yolo, cloud):
        with self._frame_lock:
            return self._inputs.snapshot(stamp_key(cloud.header.stamp), yolo, cloud,
                                         self._camera.epoch, self._session, self._config_digest)

    def _current(self, inputs):
        """Recheck after each slow stage, including before publishing."""
        with self._frame_lock:
            if (self._stopping or inputs.epoch != self._camera.epoch
                    or inputs.session != self._session or inputs.config_digest != self._config_digest
                    or not self._current_instance(inputs)
                    or self._preview and self._preview.invalid):
                return False
            if self._stamp_age_sec(inputs.cloud.header.stamp) > self._cloud_max_age:
                return False
            return not self._observations or self._observations.accepts(inputs.yolo, inputs.stamp_ns)

    def _submit(self, pair):
        if not pair or self._stopping:
            return
        yolo, cloud = pair
        if not self._current_instance(yolo) or yolo.header.stamp != cloud.header.stamp:
            return
        inputs = self._snapshot(yolo, cloud)
        if not self._current(inputs):
            return
        identity = (inputs.epoch, inputs.generation, inputs.instance_id)
        if (self._watermark and self._watermark[0] == identity
                and inputs.stamp_ns <= self._watermark[1]):
            return
        self._watermark = (identity, inputs.stamp_ns)
        self._workers.submit(inputs)

    def _cloud_cb(self, msg):
        with self._frame_lock:
            key = self._observe("cloud", msg)
            if not self._use_semantic:
                self._submit((self._empty_yolo_for_cloud(msg), msg))
                return
            pair = self._inputs.join.push_right(key, msg)
            if pair:
                self._submit(self._inputs.park(key, pair))

    def _yolo_cb(self, msg):
        with self._frame_lock:
            if not self._current_instance(msg):
                return
            key = self._observe("detections", msg)
            pair = self._inputs.join.push_left(key, msg)
            if pair:
                self._submit(self._inputs.park(key, pair))

    def _emit_ready_joins(self):
        deadline = getattr(self, "_gc_post_epoch_deadline", 0.0)
        if deadline and time.monotonic() >= deadline:
            self._gc_post_epoch_deadline = 0.0
            if self._gc_on_epoch:
                self._gc_on_epoch()
        with self._frame_lock:
            self._submit(self._inputs.ready())

    def _raw_depth_cb(self, msg):
        with self._frame_lock:
            self._inputs.add_image(self._observe("depth", msg), msg)

    def _instance_mask_cb(self, msg):
        with self._frame_lock:
            self._inputs.add_image(self._observe("instance_mask", msg), msg, instance=True)

    def _label_mask_cb(self, msg):
        with self._frame_lock:
            self._inputs.add_labels(self._observe("mask", msg), msg)

    def _rgb_cb(self, msg):
        with self._frame_lock:
            key = self._observe("rgb", msg)
            image = adapters.image_array_from_msg(msg)
            if image is None:
                return
            with self._view_lock:
                self._latest_rgb = image
            try:
                view = BufferedPickupRgb.capture(image, stamp_ns=adapters.stamp_key_ns(msg.header.stamp),
                                                 optical_frame_id=msg.header.frame_id, encoding=msg.encoding)
            except (TypeError, ValueError, AttributeError):
                view = None
            self._inputs.add_rgb(key, view)

    def _support_info_cb(self, msg):
        """Latch camera calibration. Changed intrinsics revoke previous acquisitions."""
        if getattr(self, "_pickup_evidence", None):
            self._pickup_evidence.note("depth_info", msg)
        k = msg.k
        from luggage_perception.semantic_point_filter import CameraIntrinsics
        intr = CameraIntrinsics(
            fx=float(k[0]), fy=float(k[4]),
            cx=float(k[2]), cy=float(k[5]),
            width=int(msg.width), height=int(msg.height))
        with self._frame_lock:
            old = self._inputs.intrinsics
            fields = ("fx", "fy", "cx", "cy", "width", "height")
            if old and any(getattr(intr, key) != getattr(old, key) for key in fields):
                self._reset_camera()
            self._inputs.intrinsics = intr

    def _current_instance(self, msg):
        if not self._use_semantic or not self._box_epoch_seen:
            return True
        return (int(msg.generation) == int(self._box_generation)
                and str(msg.instance_id) == str(self._box_id))

    def _prepare_and_publish(self, inputs, timing):
        if not self._current(inputs):
            return None
        optical_frame = inputs.yolo.header.frame_id
        if (inputs.depth is not None and inputs.yolo.detections and
                (not optical_frame or optical_frame != inputs.depth.header.frame_id)):
            top = "DETECT_ACQUISITION_MISMATCH"
        else:
            top = self._prepare_top(inputs, timing)
        with self._frame_lock:
            if not self._current(inputs):
                return None
            self._publish_top(inputs.cloud, inputs.yolo, top, inputs.epoch)
        return top
