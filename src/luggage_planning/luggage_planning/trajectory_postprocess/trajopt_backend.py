"""TrajOpt geometry proposal through the supported Tesseract planner interface.

Returns joint positions only. Native retiming and independent certification are
mandatory; this optimizer's collision verdict never authorizes execution.
"""
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
import numpy as np


def optimize_rows(environment, joint_names, rows, anchors, *, remaining_s, settings=None, diagnostics=None):
    from tesseract_robotics.tesseract_common import ManipulatorInfo
    from tesseract_robotics import tesseract_command_language as commands
    from tesseract_robotics import tesseract_motion_planners_trajopt as trajopt
    from tesseract_robotics.tesseract_motion_planners import PlannerRequest

    from .optimizer_settings import OptimizerSettings
    settings = settings or OptimizerSettings()
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 6 or len(rows)<2 or not np.all(np.isfinite(rows)):
        raise ValueError('TRAJOPT_SIX_FINITE_RAW_JOINTS_REQUIRED')
    if remaining_s <= 0:
        raise TimeoutError('TRAJOPT_DEADLINE')
    if len(rows)==2:
        if anchors:
            raise ValueError('TRAJOPT_INVALID_INTERIOR_ANCHOR')
        # Acceleration smoothness requires at least three states. A midpoint is
        # an initial guess only, never a collision witness or a fixed waypoint.
        rows = np.vstack((rows[0],(rows[0]+rows[1])/2.,rows[1]))
    namespace = 'PostprocessTrajOpt'
    manipulator = ManipulatorInfo()
    manipulator.manipulator = 'elfin_arm'
    manipulator.working_frame = 'world'
    manipulator.tcp_frame = 'suction_contact_frame'
    program = commands.CompositeInstruction('PATH')
    program.setManipulatorInfo(manipulator)
    fixed = {0, len(rows)-1, *anchors}
    for index, row in enumerate(rows):
        waypoint = commands.JointWaypoint(list(joint_names), row)
        waypoint.setIsConstrained(index in fixed)
        instruction = commands.MoveInstruction(
            commands.JointWaypointPoly_wrap_JointWaypoint(waypoint),
            commands.MoveInstructionType_FREESPACE, 'ANCHOR' if index in fixed else 'FREE')
        program.appendMoveInstruction(commands.MoveInstructionPoly_wrap_MoveInstruction(instruction))
    profiles = commands.ProfileDictionary()
    anchor_profile = trajopt.TrajOptDefaultPlanProfile()
    free_profile = trajopt.TrajOptDefaultPlanProfile()
    free_profile.joint_constraint_config.enabled = False
    free_profile.joint_cost_config.enabled = False
    for name, profile in [('ANCHOR', anchor_profile), ('FREE', free_profile)]:
        profiles.addProfile(namespace, name, profile)
    composite = trajopt.TrajOptDefaultCompositeProfile()
    composite.smooth_velocities = True
    composite.smooth_accelerations = True
    composite.smooth_jerks = False
    composite.velocity_coeff = np.ones(6)
    composite.acceleration_coeff = np.ones(6)
    composite.collision_constraint_config.enabled = True
    # Frozen obstacle envelopes already contain the production margins.
    composite.collision_constraint_config.safety_margin = -PENETRATION_TOLERANCE_M
    collision_type = {
        "discrete": trajopt.CollisionEvaluatorType_SINGLE_TIMESTEP,
        "cast_continuous": trajopt.CollisionEvaluatorType_CAST_CONTINUOUS,
        "discrete_continuous": trajopt.CollisionEvaluatorType_DISCRETE_CONTINUOUS,
    }[settings.trajopt_collision_mode]
    composite.longest_valid_segment_fraction = 0.
    composite.longest_valid_segment_length = settings.trajopt_segment_length
    composite.collision_constraint_config.type = collision_type
    composite.collision_cost_config.enabled = True
    composite.collision_cost_config.safety_margin = .01
    composite.collision_cost_config.type = collision_type
    profiles.addProfile(namespace, 'PATH', composite)
    # Version0.5.1 exposes only the abstract solver profile. Use the planner's
    # default solver, with the outer compute-only process enforcing the hard
    # wall deadline (including scene creation); never run this on a ROS executor.
    environment.setState(list(joint_names), rows[0])
    request = PlannerRequest()
    request.env = environment
    request.instructions = program
    request.profiles = profiles
    request.format_result_as_input = False
    response = trajopt.TrajOptMotionPlanner(namespace).solve(request)
    if not response.successful:
        raise ValueError('TRAJOPT_NO_VALID_SOLUTION:'+str(response.message))
    result = []
    for instruction in response.results.flatten():
        move = commands.InstructionPoly_as_MoveInstructionPoly(instruction)
        waypoint = commands.WaypointPoly_as_StateWaypointPoly(move.getWaypoint())
        if list(waypoint.getNames()) != list(joint_names):
            raise ValueError('TRAJOPT_JOINT_ORDER_CHANGED')
        result.append(np.asarray(waypoint.getPosition()).reshape(6))
    result = np.asarray(result)
    if result.shape != rows.shape or not np.all(np.isfinite(result)):
        raise ValueError('TRAJOPT_OUTPUT_SHAPE')
    drift = max(float(np.max(np.abs(result[index]-rows[index]))) for index in fixed)
    if diagnostics is not None:
        diagnostics('trajopt_anchor_residual', maximum_rad=drift,
                    projected=settings.project_exact_anchors)
    # Projection restores the contractual coordinates, not a tolerance waiver.
    # Every changed edge is checked against the original scene by the native worker.
    for index in fixed:
        if not settings.project_exact_anchors and np.max(np.abs(result[index]-rows[index])) > 1e-8:
            raise ValueError('TRAJOPT_ANCHOR_CHANGED')
        # Preserve exact original winding/coordinates at constrained anchors.
        result[index] = rows[index]
    return result
