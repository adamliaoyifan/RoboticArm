"""Compose the existing native planning ports; no alternative collision core."""
from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
from luggage_planning.joint_operation.geometric_check import NativeGeometricPathCheck
from luggage_planning.joint_operation.ik import NativeSnapshotIKPort
from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_planning.standalone.planner import SnapshotMotionPlanner


def motion_planner(context, *, record):
    node, model, param = context.node, context.model, context.param
    def recorder(port):
        return lambda kind, value: record(port+'_'+kind, value)
    velocity = float(param('velocity_scale', .2))
    acceleration = float(param('acceleration_scale', .1))
    vmax, amax = cartesian_joint_limits(velocity, acceleration)
    return SnapshotMotionPlanner(model,
        NativeSnapshotIKPort(node, model, recorder=recorder('independent_ik')),
        NativeSnapshotConnectionPort(node, recorder=recorder('independent_connection')),
        NativeGeometricPathCheck(node, recorder=recorder('independent_geometry')),
        NativeSinglePathCertificationPort(node, model, velocity_limits=(vmax,)*6,
            acceleration_limits=(amax,)*6, max_samples=50000, recorder=record),
        velocity_scale=velocity, acceleration_scale=acceleration)
