"""Node-layer conversion and bounded capture of a consumed detection frame.

The node takes same-stamp snapshots under its locks. This adapter owns capture
selection, decoding diagnostics and the writer; it never reads node state.
"""
import time
import numpy as np
from luggage_perception import ros_message_adapters as adapters


class DetectorFrameCapture:
    def __init__(self, warn):
        self.warn = warn
        self._frame_capture = None

    def enabled(self):
        return self._capture_store() is not None

    def _capture_store(self):
        store = getattr(self, "_frame_capture", None)
        if store is False:
            return None
        if store is None:
            import os
            root = os.environ.get("ELFIN_AMBIGUITY_CAPTURE")
            if not root:
                self._frame_capture = False
                return None
            from luggage_perception.ambiguity_capture import FrameCapture
            store = FrameCapture(root)
            store.start()
            self._frame_capture = store
        return store

    def record(self, *, yolo_msg, cloud_msg, cloud_key, fields, n_det, inst_px,
               ambiguous, box_id, inst_msg, depth_msg, label_msg, rgb, intr):
        """Snapshot this joined frame. Disk I/O is not on this call."""
        try:
            cap = self._capture_store()
            if cap is None or cloud_key is None:
                return
            points = int(fields.get("n_cargo_points") or 0)
            if ambiguous:
                role = "anomaly"
            elif points > 0 and (n_det == 1 or int(inst_px or 0) > 0):
                role = "control"
            else:
                return
            epoch = {
                "generation": int(getattr(yolo_msg, "generation", 0) or 0),
                "instance_id": str(
                    getattr(yolo_msg, "instance_id", "") or box_id or ""),
            }
            if cap.already_pinned(epoch, role):
                cap.note_repeat(epoch, role)
                return
            components = {
                "detections": [{
                    "label": int(det.label),
                    "prompt": str(det.prompt),
                    "confidence": float(det.confidence),
                    "bbox": [int(v) for v in det.bbox],
                } for det in (getattr(yolo_msg, "detections", None) or [])],
                "cloud_summary": {
                    "n_cargo_points": points,
                    "pca_reason": str(fields.get("pca_reason") or ""),
                },
            }
            missing = {}
            if inst_msg is None:
                missing["instance_mask"] = "not_in_buffer_at_consume"
            else:
                arr = adapters.mono16_array_from_msg(inst_msg)
                if arr is None:
                    missing["instance_mask"] = "decode_failed"
                else:
                    components["instance_mask"] = np.array(arr, copy=True)
            if depth_msg is None:
                missing["depth"] = "not_in_buffer_at_consume"
            else:
                depth = adapters.depth_array_from_msg(depth_msg)
                if depth is None:
                    missing["depth"] = "decode_failed"
                else:
                    components["depth"] = np.array(depth, copy=True)
            if rgb is None:
                missing["rgb"] = "not_buffered_at_stamp"
            else:
                components["rgb"] = rgb
            if label_msg is None:
                missing["label_map"] = "not_in_buffer_at_consume"
            else:
                label = adapters.image_array_from_msg(label_msg)
                if label is None:
                    missing["label_map"] = "decode_failed"
                else:
                    components["label_map"] = np.array(label, copy=True)
            if intr is None:
                missing["intrinsics"] = "no_camera_info"
            else:
                components["intrinsics"] = {
                    "fx": float(intr.fx), "fy": float(intr.fy),
                    "cx": float(intr.cx), "cy": float(intr.cy),
                    "width": int(intr.width), "height": int(intr.height),
                }
            try:
                from sensor_msgs_py import point_cloud2 as pc2
                raw = np.array(list(pc2.read_points(
                    cloud_msg, field_names=("x", "y", "z"), skip_nans=True)))
                if raw.size:
                    components["cloud"] = np.stack(
                        [raw["x"], raw["y"], raw["z"]], 1).astype(np.float32)
                else:
                    missing["cloud"] = "empty_cloud"
            except Exception:
                missing["cloud"] = "decode_failed"
            stamp_ns = int(cloud_key[0]) * 1000000000 + int(cloud_key[1])
            cap.consume(
                stamp_ns, epoch, role, components, missing,
                now=time.monotonic())
        except Exception as exc:  # noqa: BLE001 - capture must not stop detect
            self.warn("frame capture failed: %s" % exc)
