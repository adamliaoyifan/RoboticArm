"""Typed trajectory serialization shared by independent planning and pickup.

This adapter performs no route search, scene mutation or motion authorization.
The wire fields intentionally preserve the existing V2 boundary representation.
"""
from luggage_msgs.msg import MotionSegment

def _leg_record(name, trajectory, request_id, scene_revision, stamp_ns):
    points = [{
        "positions": [float(v) for v in trajectory.positions[i]],
        "velocities": [float(v) for v in trajectory.velocities[i]],
        "accelerations": [float(v) for v in
                          trajectory.accelerations[i]],
        "effort": [],
        "time_from_start_ns": int(trajectory.time_from_start_ns[i]),
    } for i in range(len(trajectory.positions))]
    return {
        "contract_version": 2,
        "request_id": str(request_id),
        "scene_revision": str(scene_revision),
        "stamp_ns": int(stamp_ns),
        "time_basis": "robot_state",
        "name": str(name),
        "segment_type": "joint_path",
        "target_link": "suction_contact_frame",
        "policy_valid": True,
        "keep_tool_down": True,
        "keep_camera_down": False,
        "lock_wrist": False,
        "allow_ompl_fallback": False,
        "required_cartesian_fraction": 0.0,
        "target_pose": None,
        "waypoints": [],
        "joint_trajectory": {
            "contract_version": 2,
            "kind": "joint_trajectory",
            "request_id": str(request_id),
            "scene_revision": str(scene_revision),
            "stamp_ns": int(stamp_ns),
            "time_basis": "robot_state",
            "angle_unit": "rad",
            "joint_names": list(trajectory.joint_names),
            "points": points,
        },
    }


def _route_boundary(request_id, scene_revision, time_basis):
    from luggage_description.frame_diagnostics import BoundaryContext
    return BoundaryContext(
        interface_id="F15", producer="route_producer",
        consumer="motion_executor",
        request_id=str(request_id), scene_revision=str(scene_revision),
        frame_id="world", reference="suction_contact_frame",
        time_basis=str(time_basis))


def _route_motion_messages(legs, request):
    """Admit + encode each certified route leg as a typed joint-path."""
    from luggage_planning.motion.motion_frame_adapters import message_from_admitted
    from luggage_planning.motion.motion_frame_contracts import (
        TARGET_LINK, ExecutionContext,
    )
    boundary = _route_boundary(
        request["request_id"], request["scene_revision"], "robot_state")
    context = ExecutionContext(boundary, TARGET_LINK, "world")
    return [message_from_admitted(dict(leg), context) for leg in legs]


def _route_carry_segments(legs, request):
    """v1-compatible joint-path views of the same certified legs."""
    from trajectory_msgs.msg import JointTrajectoryPoint

    segments = []
    for leg in legs:
        segment = MotionSegment()
        segment.name = str(leg.get("name") or "route_leg")
        segment.type = "joint_path"
        segment.allow_ompl_fallback = False
        segment.keep_tool_down = True
        joint = leg.get("joint_trajectory") or {}
        for point in joint.get("points") or ():
            knot = JointTrajectoryPoint()
            knot.positions = [float(v) for v in point.get("positions") or ()]
            knot.velocities = [
                float(v) for v in point.get("velocities") or ()]
            knot.accelerations = [
                float(v) for v in point.get("accelerations") or ()]
            time_ns = int(point.get("time_from_start_ns") or 0)
            knot.time_from_start.sec, knot.time_from_start.nanosec = divmod(
                time_ns, 10 ** 9)
            segment.joint_waypoints.append(knot)
        segments.append(segment)
    return segments

