"""ROS adapters for SelectPlacePathV2 and BuildMotionSequenceV2.

Numeric conversion lives in ``place_tcp``. This module decodes generated
messages through the v2 bindings before that helper runs. Producer map
identity stays on the surface; the request hash and revision are only the
consumer expectation.
"""

from __future__ import division

import json

from geometry_msgs.msg import Pose
from luggage_msgs.msg import MotionSegment, PoseContractV2
from luggage_msgs.srv import BuildMotionSequenceV2, SelectPlacePathV2

from luggage_description.frame_contracts import (
    ContractError,
    finite_number,
    require_equal,
    unit_quaternion,
    validate_envelope,
)
from luggage_description.frame_diagnostics import BoundaryContext
from luggage_description.ros_frame_bindings.identity import identity_from_message
from luggage_description.ros_frame_bindings.poses import pose_from_message
from luggage_description.ros_frame_bindings.surfaces import surface_from_message
from luggage_planning.place.place_tcp import (
    container_transform_dict,
    grasp_dict_from_contract,
)


def boundary_context(request_id, scene_revision, frame_id, reference,
                     geometry_hash="", map_revision=None, interface_id="F13"):
    """Consumer expectation. Callers pass request fields, not surface fields."""
    return BoundaryContext(
        interface_id=interface_id,
        producer="place_service",
        consumer="trajectory_selector",
        request_id=str(request_id),
        scene_revision=str(scene_revision),
        frame_id=str(frame_id),
        reference=str(reference or ""),
        time_basis="scene",
        geometry_hash=str(geometry_hash or ""),
        map_revision=map_revision,
    )


def _xyz(values):
    return [float(values[0]), float(values[1]), float(values[2])]


def _require_box_wdh(values):
    """Three finite, positive payload dimensions. NaN must not build legs."""
    numbers = list(values)
    if len(numbers) != 3:
        raise ContractError(
            "INVALID_NUMERIC_PAYLOAD", "box_wdh", "3 positive finite numbers",
            numbers)
    admitted = []
    for index, value in enumerate(numbers):
        number = finite_number(float(value), "box_wdh[%d]" % index)
        if number <= 0.0:
            raise ContractError(
                "INVALID_NUMERIC_PAYLOAD", "box_wdh[%d]" % index,
                "positive", number)
        admitted.append(number)
    return admitted


def _fill_identity(identity, record):
    identity.contract_version = int(record["contract_version"])
    identity.frame_id = str(record["frame_id"])
    identity.length_unit = str(record["length_unit"])
    identity.stamp_valid = True
    identity.stamp_ns = int(record["stamp_ns"])
    identity.time_basis = str(record["time_basis"])
    identity.scene_revision = str(record["scene_revision"])
    identity.request_id = str(record["request_id"])


def pose_message(record):
    message = PoseContractV2()
    _fill_identity(message.identity, record)
    message.reference = str(record["reference"])
    message.orientation_semantics = str(record["orientation_semantics"])
    message.pose.position.x = float(record["position"][0])
    message.pose.position.y = float(record["position"][1])
    message.pose.position.z = float(record["position"][2])
    quat = record["quaternion_xyzw"]
    message.pose.orientation.x = float(quat[0])
    message.pose.orientation.y = float(quat[1])
    message.pose.orientation.z = float(quat[2])
    message.pose.orientation.w = float(quat[3])
    return message


def _pose_msg(record):
    pose = Pose()
    pose.position.x = float(record["position"][0])
    pose.position.y = float(record["position"][1])
    pose.position.z = float(record["position"][2])
    quat = record["quaternion_xyzw"]
    pose.orientation.x = float(quat[0])
    pose.orientation.y = float(quat[1])
    pose.orientation.z = float(quat[2])
    pose.orientation.w = float(quat[3])
    return pose


def _require_request_id(request_id):
    if not isinstance(request_id, str) or not request_id.strip():
        raise ContractError(
            "MISSING_IDENTITY", "request_id", "nonempty", request_id)
    return request_id


def _admit_grasp(message, request_id, scene_revision):
    """Grasp is a box-frame offset, not a pose profile.

    Identity still has to be v2: version, stamp, unit, and scene. The
    reference is the source frame and orientation_semantics is the target.
    """
    identity = identity_from_message(message.identity)
    validate_envelope(identity, scene_revision)
    require_equal(identity, "request_id", request_id, "REQUEST_IDENTITY_MISMATCH")
    position = [
        finite_number(float(getattr(message.pose.position, name)), "grasp.position")
        for name in ("x", "y", "z")]
    quaternion = [
        float(getattr(message.pose.orientation, name))
        for name in ("x", "y", "z", "w")]
    unit_quaternion(quaternion, "grasp.quaternion_xyzw")
    return {
        "reference": str(message.reference),
        "orientation_semantics": str(message.orientation_semantics),
        "position": position,
        "quaternion_xyzw": quaternion,
        "scene_revision": identity["scene_revision"],
        "contract_version": identity["contract_version"],
        "request_id": identity["request_id"],
        "frame_id": identity["frame_id"],
        "stamp_ns": identity["stamp_ns"],
    }


def _admit_slot(message, request_id, scene_revision, interface_id):
    context = boundary_context(
        request_id, scene_revision, "container_link", "box_center",
        interface_id=interface_id)
    return pose_from_message(message, "slot", context)


def request_dict(message):
    from luggage_planning.attachment.attachment_geometry_transport import geometry_from_message
    from luggage_planning.planning_contract._base import ContractViolation
    try:
        conservative_geometry = geometry_from_message(message.conservative_geometry)
    except ContractViolation as error:
        raise ContractError('ATTACHMENT_GEOMETRY_INVALID', 'conservative_geometry',
                            'confirmed attachment output', str(error)) from error
    if not message.slots:
        raise ContractError("MISSING_IDENTITY", "slots", "nonempty", [])
    request_id = _require_request_id(str(message.request_id))
    scene = str(message.slots[0].identity.scene_revision)
    slots = [
        _admit_slot(slot, request_id, scene, "F13") for slot in message.slots]
    start = pose_from_message(
        message.start_tcp, "map_tcp",
        boundary_context(
            request_id, scene, "container_link", "suction_contact_frame",
            interface_id="F13"))
    grasp = _admit_grasp(message.grasp, request_id, scene)
    # The latched map correlates as map-rev-<revision>, not as this
    # select request. Scene, hull, and revision still have to match.
    surface_request = str(message.surface.identity.request_id or "")
    surface = surface_from_message(
        message.surface,
        boundary_context(
            surface_request, scene, "container_link", "",
            geometry_hash=str(message.geometry_hash),
            map_revision=int(message.map_revision),
            interface_id="F13"))
    stamp = None if message.container_stamp_is_null else int(
        message.container_stamp_ns)
    transform = container_transform_dict(
        message.container_source_frame, message.container_target_frame,
        message.container_translation, message.container_quaternion_xyzw,
        stamp, scene)
    return {
        "request_id": request_id,
        "scene_revision": scene,
        "box_wdh": _xyz(message.box_wdh),
        "conservative_geometry": conservative_geometry,
        "slots": slots,
        "slot_scores": [float(v) for v in message.slot_scores],
        "surface": surface,
        "inner_size": _xyz(message.inner_size),
        "geometry_hash": str(message.geometry_hash),
        "map_revision": int(message.map_revision),
        "start_tcp": start,
        "start_joints": [float(v) for v in message.start_joints],
        "grasp": grasp,
        "container_transform": transform,
        "excluded_ids": [str(v) for v in message.excluded_ids],
        "box_id": str(getattr(message, "box_id", "") or ""),
        "generation": int(getattr(message, "generation", 0) or 0),
    }








def _reject(response, error):
    """Named refusal for the select surface — never an exception out of
    the service callback ([ST09-I] reason-loss fix: a bad request must
    surface its own code, not kill the node as a 150 s client timeout).
    """
    response.success = False
    response.reason_code = str(getattr(error, "code", None)
                               or "SELECT_REFUSED")
    response.slot_index = -1
    response.rows_json = json.dumps(
        {"error": str(getattr(error, "code", None) or "SELECT_REFUSED"),
         "detail": str(error)[:300]})
    return response






def empty_select_response():
    return SelectPlacePathV2.Response()


def empty_build_response():
    return BuildMotionSequenceV2.Response()

from luggage_planning.adapters.trajectory_records import _route_boundary, _route_motion_messages, _route_carry_segments
