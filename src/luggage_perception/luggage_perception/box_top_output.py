"""Single-acquisition geometry handoff. No seal or pickup decision."""

from dataclasses import dataclass
import math

from luggage_perception.target_association import target_association_ambiguous


@dataclass(frozen=True)
class TopAcquisition:
    """Borrowed inputs stay alive until the evaluator releases this frame."""
    top: object
    depth: object
    depth_msg: object
    intrinsics: object
    transform: object
    region: object
    from_mask: bool
    bbox: object
    rgb: object


def fill_top_message(msg, yolo, cloud_header, frame, acquisition, min_confidence):
    msg.header.stamp = cloud_header.stamp
    msg.header.frame_id = frame
    msg.frame_seq = yolo.frame_seq
    msg.generation = yolo.generation
    msg.instance_id = yolo.instance_id
    msg.yolo_optical_frame = yolo.header.frame_id
    if isinstance(acquisition, str):
        msg.reason = acquisition
        return msg
    top = acquisition.top
    depth_header = acquisition.depth_msg.header
    if (cloud_header.stamp != yolo.header.stamp or depth_header.stamp != cloud_header.stamp
            or not frame or not depth_header.frame_id
            or depth_header.frame_id != yolo.header.frame_id):
        msg.reason = "DETECT_ACQUISITION_MISMATCH"
        return msg
    if not yolo.detections or target_association_ambiguous(
            len(yolo.detections), int(acquisition.from_mask)):
        msg.reason = "DETECT_TARGET_ASSOCIATION_AMBIGUOUS"
        return msg
    x, y = map(float, top.center_xy)
    nx, ny, nz = map(float, top.plane_basis[2])
    if (not all(math.isfinite(v) for v in
                (x, y, top.top_z, nx, ny, nz, top.width, top.depth, top.yaw, top.confidence))
            or min(top.width, top.depth, nz) <= 0
            or not math.isclose(math.hypot(nx, ny, nz), 1., abs_tol=1e-6)):
        msg.reason = "DETECT_INVALID_TOP"
        return msg
    if top.confidence < min_confidence:
        msg.reason = "DETECT_LOW_CONFIDENCE"
        return msg
    msg.center.x, msg.center.y, msg.center.z = x, y, float(top.top_z)
    msg.normal.x, msg.normal.y, msg.normal.z = nx, ny, nz
    msg.width, msg.depth = float(top.width), float(top.depth)
    msg.yaw, msg.yaw_valid = float(top.yaw), bool(top.yaw_valid)
    msg.confidence = float(top.confidence)
    msg.valid, msg.reason = True, "ok"
    return msg
