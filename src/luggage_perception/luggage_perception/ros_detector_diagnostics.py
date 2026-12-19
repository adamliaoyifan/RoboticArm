"""Diagnostic projections of the consumed acquisition and completed frame."""

import json
import math

from std_msgs.msg import String

from . import ros_message_adapters as adapters
from .detection_frame_join import stamp_key
from .motion_stability_filter import detection_replay_fields


def _detection_frame_size(frame):
    """WDH stored on this frame, or None when the frame has no PCA box."""
    box = getattr(frame, "box", None)
    if box is None or not bool(getattr(frame, "pca_valid", False)):
        return None
    return [float(box.width), float(box.depth), float(box.height)]


class DetectorDiagnostics:
    """Read-only node-layer formatters. Service reads are recorded separately."""

    def _dynamic_plane_detail(self, result):
        """Why the dynamic top plane gate rejected this acquisition."""
        cands = tuple(getattr(result, "plane_candidates", ()) or ())
        if not cands:
            return "no plane within normal_tol_deg=%.1f" % (
                self._dynamic_config.normal_tol_deg)
        parts = []
        for cand in cands[:4]:
            normal = getattr(cand, "normal", None) or (0.0, 0.0, 1.0)
            nz = min(1.0, abs(float(normal[2])))
            tilt = math.degrees(math.acos(nz))
            parts.append(
                "id=%s tilt=%.1fdeg inliers=%s area=%s mask=%.2f reason=%s"
                % (cand.plane_id, tilt, cand.inliers, cand.connected_area,
                   float(cand.mask_support), cand.rejected_reason or "-"))
        return "candidates " + "; ".join(parts)

    def _format_stream_warning(self, reason, n_points):
        text = "luggage_detector: stream %s (n=%d)" % (reason, int(n_points))
        if reason == "DETECT_TF_FAILED" and self._last_tf_error:
            text = "%s: %s" % (text, self._last_tf_error)
        return text

    def _publish_stream_stats(self, frame, fields, support, yolo_msg, cloud_msg):
        raw_counts = dict(self._inputs.counts)
        raw_lookup = dict(self._last_raw_lookup)
        raw_buffer_len = len(self._inputs)
        record = {
            "stamp": (
                float(cloud_msg.header.stamp.sec)
                + 1e-9 * float(cloud_msg.header.stamp.nanosec)),
            "stamp_key": [
                int(cloud_msg.header.stamp.sec),
                int(cloud_msg.header.stamp.nanosec),
            ],
            "frame_seq": int(frame.frame_seq),
            "generation": int(frame.generation),
            "instance_id": str(frame.instance_id),
            "yolo_count": int(len(yolo_msg.detections)),
            "pca_valid": bool(fields["pca_valid"]),
            "pca_reason": str(fields["pca_reason"]),
            "tf_error": str(self._last_tf_error or ""),
            "pca_source": str(fields["pca_source"]),
            "pca_confidence": float(fields["pca_confidence"]),
            "n_cargo_points": int(fields["n_cargo_points"]),
            "geometry_level": int(frame.geometry_level),
            "support_valid": bool(support["support_valid"]),
            "support_reason": str(support["support_reason"]),
            "support_gate": str(support["support_gate"]),
            "support_inliers": int(support["support_inliers"]),
            "support_sample_admitted": bool(
                support.get("support_sample_admitted")),
            "support_window_count": int(
                support.get("support_window_count") or 0),
            "support_window_size": int(
                support.get("support_window_size") or 5),
            "support_history_instance_id": str(
                support.get("support_history_instance_id") or frame.instance_id),
            "support_history_generation": int(
                support.get("support_history_generation") or frame.generation),
            "timing_ms": dict(self._timing),
            "raw_buffer_len": int(raw_buffer_len),
            "raw_buffer_maxlen": int(self._inputs.capacity),
            "raw_counts": raw_counts,
            "estimate_coalesced": int(self._workers.queue.coalesced),
            "suction_drops": int(self._workers.drops),
            "raw_lookup": raw_lookup,
            "filter_stats": self._filter_stats or {},
        }
        self._stream_stats_pub.publish(
            String(data=json.dumps(record, sort_keys=True)))

    def _frame_window_rows(self, selected_stamp_ns):
        """Every DetectionFrame currently available to latest()."""
        rows = []
        for stamp, frame in self._frame_window.snapshot():
            stamp_ns = adapters.stamp_key_ns(frame.header.stamp)
            gate = self._support_gate_by_key.get(
                stamp_key(frame.header.stamp), "")
            rows.append({
                "stamp": float(stamp),
                "stamp_ns": stamp_ns,
                "generation": int(frame.generation),
                "instance_id": str(frame.instance_id),
                "pca_source": str(frame.pca_source),
                "pca_valid": bool(frame.pca_valid),
                "pca_reason": str(frame.pca_reason),
                "n_cargo_points": int(frame.n_cargo_points),
                "support_valid": bool(frame.support_valid),
                "support_reason": str(frame.support_reason),
                "support_gate": str(gate or ""),
                "geometry_level": int(frame.geometry_level),
                "size_wdh": _detection_frame_size(frame),
                "selected": stamp_ns == selected_stamp_ns,
            })
        return rows

    def _publish_diagnostics(self, source, success, confidence, reason,
                             detected=None):
        now_sec = self.get_clock().now().nanoseconds / 1e9
        ctype = self.get_clock().clock_type
        clock_name = ctype.name if hasattr(ctype, "name") else str(ctype)
        record = {
            "stamp": now_sec,
            "source": source,
            "success": bool(success),
            "confidence": float(confidence),
            "reason": str(reason),
        }
        record.update(detection_replay_fields(
            self._status_data(),
            self._last_cloud_stamp_sec,
            now_sec,
            clock_name,
        ))
        record["box_generation"] = int(self._box_generation)
        record["box_id"] = str(self._box_id)
        stats = self._filter_stats or {}
        record["cargo_generation"] = int(stats.get("generation") or 0)
        record["cargo_n_points"] = int(
            stats.get("last_cargo_n_points", stats.get("n_points", 0)) or 0)
        record["cargo_source"] = str(stats.get("source") or "")
        record["support_mode"] = self._support_mode
        record["selected_stamp"] = self._last_selected_stamp
        record["auth_reads"] = list(self._auth_reads)
        estimates = self._workers.queue
        if estimates is not None:
            record["estimate_queue_trace"] = estimates.trace_snapshot()
        if detected is not None:
            record["detected"] = {
                "id": detected.id,
                "position": [
                    detected.pose.position.x,
                    detected.pose.position.y,
                    detected.pose.position.z,
                ],
                "orientation": [
                    detected.pose.orientation.x,
                    detected.pose.orientation.y,
                    detected.pose.orientation.z,
                    detected.pose.orientation.w,
                ],
                "size": [detected.width, detected.depth, detected.height],
                "yaw_valid": bool(getattr(detected, "yaw_valid", False)),
                "aspect_ratio": float(getattr(detected, "aspect_ratio", 0.0)),
                "acquisition_stamp": (
                    detected.header.stamp.sec
                    + 1e-9 * detected.header.stamp.nanosec),
                "acquisition_frame": str(detected.header.frame_id),
                "top_surface_z": float(
                    detected.top_surface_pose.position.z),
                "top_surface_valid": bool(detected.top_surface_valid),
                "height_valid": bool(detected.height_valid),
                "height_source": int(detected.height_source),
            }
        payload = String(data=json.dumps(record, sort_keys=True))
        self._diag_pub.publish(payload)
        self._latest_pub.publish(payload)
