"""Bind initial support treatment to measured geometry and the fixed lift.

This adapter supplies evidence to the independent native geometric policy. It
does not approve support contacts itself and does not change a scene's ACM.
"""
import numpy as np
from scipy.spatial.transform import Rotation

from luggage_planning.placement_prior.contracts import Transform


def _pose(transform):
    from geometry_msgs.msg import Pose
    result = Pose()
    result.position.x, result.position.y, result.position.z = transform.translation
    (result.orientation.x, result.orientation.y, result.orientation.z,
        result.orientation.w) = transform.quaternion_xyzw
    return result


def pickup_departure(scene, geometry, start_tool, finish_tool):
    """Known configured support identity; scene admission checks its geometry."""
    from luggage_msgs.msg import PickupDepartureV2
    result = PickupDepartureV2()
    supports = [obj for obj in scene.world.collision_objects if obj.id == 'pickup_platform']
    if not supports:
        return result  # Disabled platform / isolated legacy fixture, no exemption.
    if len(supports) != 1:
        raise ValueError('PICKUP_SUPPORT_DUPLICATE')
    result.support_object_id = 'pickup_platform'
    result.nominal_dimensions_wdh = list(geometry.measured_dimensions_wdh)
    result.tool_from_nominal_box = _pose(Transform(
        geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw))
    result.world_from_start_tool = _pose(start_tool)
    result.world_from_finish_tool = _pose(finish_tool)
    return result


def bind_departure_leg(wire_leg, scene, geometry, start_tool, finish_tool, payload_id):
    if wire_leg.edge_id != 'pick_lift':
        return
    wire_leg.pickup_departure = pickup_departure(scene, geometry, start_tool, finish_tool)
    if wire_leg.pickup_departure.support_object_id:
        wire_leg.support_payload_id = payload_id
        wire_leg.support_object_id = wire_leg.pickup_departure.support_object_id


def lift_reference_from_plan(model, plan):
    """Recover the fixed outward lift reference from the issued endpoint FK.

    The plan preserves timed joint endpoints. Their FK has ordinary local IK
    residuals, while the intended straight lift retains the original measured
    tool orientation. Project once and require the existing endpoint model to
    match; this is not a new collision tolerance or a changed trajectory.
    """
    lift = next(leg for leg in plan.legs if leg.name == 'pick_lift')
    start = plan.world_from_pick_tool
    actual = Transform.from_matrix(model.urdf.tcp(lift.knots[-1].positions, model.path))
    outward = -Rotation.from_quat(start.quaternion_xyzw).as_matrix()[:, 2]
    distance = float((np.asarray(actual.translation)-start.translation) @ outward)
    reference = Transform(tuple(np.asarray(start.translation)+distance*outward), start.quaternion_xyzw)
    if distance <= 0 or not model.matches(lift.knots[-1].positions, reference):
        raise ValueError('PICKUP_SUPPORT_OUTWARD_LIFT_ENDPOINT_MISMATCH')
    return reference


def scoped_support_response(result, leg):
    """Support contacts require the stronger native policy, never generic ACM."""
    descriptor = leg.pickup_departure
    enabled = bool(descriptor.support_object_id)
    if not enabled:
        return not (leg.support_payload_id or leg.support_object_id or result.support_contacts)
    if (leg.edge_id != 'pick_lift' or not leg.carrying or not leg.support_payload_id
            or leg.support_object_id != descriptor.support_object_id):
        return False
    return all({contact.body_1, contact.body_2} == {leg.support_payload_id, leg.support_object_id}
               and 0 <= contact.sample_index < leg.n_samples
               and np.isfinite(contact.depth) and contact.depth >= 0
               for contact in result.support_contacts)
