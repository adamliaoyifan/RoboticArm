"""Validate the container-to-world transform for standalone placement."""

from luggage_description.frame_contracts import (
    ContractError,
    finite_number,
    require_horizontal,
)


def container_transform_dict(source_frame, target_frame, translation,
                             quaternion_xyzw, stamp_ns, scene_revision):
    """Admit a container-to-world transform before any place selection.

    Source is ``container_link`` and target is ``world``. A null stamp is
    the static scene transform. Translation must be three finite metres.
    """
    if not isinstance(source_frame, str) or not source_frame.strip():
        raise ContractError(
            "MISSING_IDENTITY", "container_source_frame", "nonempty", source_frame)
    if not isinstance(target_frame, str) or not target_frame.strip():
        raise ContractError(
            "MISSING_IDENTITY", "container_target_frame", "nonempty", target_frame)
    if source_frame != "container_link" or target_frame != "world":
        raise ContractError(
            "FRAME_CONTRACT_MISMATCH", "container_transform",
            ["container_link", "world"], [source_frame, target_frame])
    if stamp_ns is not None and (type(stamp_ns) is not int or stamp_ns < 0):
        raise ContractError(
            "INVALID_STAMP", "container_stamp_ns",
            "nonnegative integer or explicit null", stamp_ns)
    values = list(translation)
    if len(values) != 3:
        raise ContractError(
            "INVALID_NUMERIC_PAYLOAD", "translation", "3 finite numbers", values)
    admitted = [
        finite_number(float(value), "translation[%d]" % index)
        for index, value in enumerate(values)]
    quaternion_xyzw = [float(v) for v in quaternion_xyzw]
    require_horizontal(quaternion_xyzw)
    return {
        "source_frame": source_frame,
        "target_frame": target_frame,
        "translation": admitted,
        "quaternion_xyzw": quaternion_xyzw,
        "stamp_ns": stamp_ns,
        "scene_revision": scene_revision,
    }
