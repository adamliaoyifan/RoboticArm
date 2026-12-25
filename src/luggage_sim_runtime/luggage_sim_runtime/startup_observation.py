"""Startup view intent and conservative, request-local unknown-space guard.

Pickup perception and ULD observation serve different consumers. The default
camera intent comes from the aperture and measured intrinsics; MoveIt must
still admit its whole-arm route.
The guard encloses the owner domain, including chamfer-excluded space, so an
undeclared interior is never used as an observation motion corridor.
"""
from pathlib import Path
import copy
import json
import math
import time

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import (load_scene_tf_config, world_transform,
    container_opening_aperture_corners_in_container, container_opening_axes_in_container)
from luggage_mapping.observer import ObserverConfiguration
from luggage_planning.motion.settle_criterion import SettleTracker
from luggage_sim_runtime import DEFAULT_MAP_INITIALIZATION
from luggage_sim_runtime.startup_joint_target import StartupViewJointModel, named_positions
from luggage_sim_runtime.startup_view_intent import select_startup_intent


APERTURE_VIEW = 'uld_aperture_aim'
APERTURE_GOAL_TOLERANCE_RAD = .001
SITE_GOAL_TOLERANCE_RAD = .01


def stationary_startup_joints(host, joint_names, target, tolerance, detail, *, check_live):
    """Use the operation displacement rule on fresh, post-action joint samples."""
    tracker = SettleTracker(vel_tol=.02, hold_time=.5)
    arrival = host.get_clock().now().nanoseconds
    detail.update(joint_names=joint_names, target_rad=list(target),
                  tolerance_rad=tolerance, arrival_stamp_ns=arrival)
    first = None
    last = arrival
    while True:
        time.sleep(min(.01, check_live()))
        check_live()
        state = host.joint
        if state is None:
            continue
        stamp = state.header.stamp.sec * 10**9 + state.header.stamp.nanosec
        now = host.get_clock().now().nanoseconds
        if stamp <= last or not 0 <= now - stamp <= 10**9:
            continue
        achieved = named_positions(state, joint_names)
        if first is None:
            first = stamp
        last = stamp
        if not tracker.update((stamp-first)/1e9, {}, dict(zip(joint_names, achieved))):
            continue
        delta = [q-goal for q, goal in zip(achieved, target, strict=True)]
        detail.update(achieved_rad=achieved, deviation_rad=delta,
                      max_abs_deviation_rad=max(map(abs, delta)),
                      settled_stamp_ns=stamp, samples=tracker.diagnostics()['sample_count'])
        if detail['max_abs_deviation_rad'] > tolerance:
            raise RuntimeError('STARTUP_STATIONARY_JOINTS_OUT_OF_TOLERANCE')
        return state


def initial_view_names(args, extra_views):
    explicit = getattr(args, 'views', None)
    policy = getattr(args, 'map_initialization', DEFAULT_MAP_INITIALIZATION)
    if explicit is not None:
        names = tuple(name.strip() for name in explicit.split(',') if name.strip())
    elif extra_views:
        names = tuple(extra_views)
    elif policy in ('observed-only', 'verified-empty'):
        names = (APERTURE_VIEW,)
    else:
        names = ()
    if APERTURE_VIEW in extra_views:
        raise ValueError('RESERVED_INITIAL_OBSERVATION_NAME')
    if len(names) > 3 or len(set(names)) != len(names):
        raise ValueError('INITIAL_OBSERVATION_REQUIRES_AT_MOST_THREE_DISTINCT_VIEWS')
    if policy in ('observed-only', 'verified-empty') and not names:
        raise ValueError('OBSERVED_ONLY_REQUIRES_ULD_VIEW')
    return names


def site_view(launch, extra_views, name):
    poses = yaml.safe_load(Path(launch['resolved']['robot_poses_config']).read_text())['poses']
    poses.update(extra_views)
    if name not in poses or poses[name].get('valid') is not True:
        raise ValueError('INVALID_SITE_POSE:'+name)
    values=poses[name].get('values',[])
    if len(values)!=6 or any(type(value) not in (int,float) or not math.isfinite(value) for value in values):
        raise ValueError('INVALID_SITE_POSE_JOINTS:'+name)
    return poses[name]


def unknown_interior_scene(launch):
    """Container-absolute bounds; dimensions contain HEIGHT, never upper Z."""
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive

    owner = launch['map_owner']
    descriptor = ObserverConfiguration.load(owner['geometry_file'], owner['config_file']).descriptor()
    config = load_scene_tf_config(launch['resolved']['scene_tf_config'])
    translation, rpy = world_transform(config, descriptor['frame_id'])
    rotation = Rotation.from_euler('xyz', rpy)
    floor_z_container, ceiling_z_container = descriptor['floor_z'], descriptor['ceiling_z']
    center = rotation.apply([0., 0., (floor_z_container+ceiling_z_container)/2.])+translation
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, center)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = rotation.as_quat()
    obstacle = CollisionObject(id='diagnostic-startup-unknown-interior', operation=CollisionObject.ADD)
    obstacle.header.frame_id = 'world'
    obstacle.pose.orientation.w = 1.
    obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
        dimensions=[descriptor['length'], descriptor['width'], ceiling_z_container-floor_z_container])]
    obstacle.primitive_poses = [pose]
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.world.collision_objects = [obstacle]
    return scene


def aperture_camera_pose(launch, intrinsics):
    """Aim optical +Z through the opening; fit it using measured intrinsics.

    This is a single bounded motion intent, not visibility, IK or coverage
    evidence. The opening geometry is scene-authoritative, not a simulation mesh.
    Standoff fits the actual aperture into the calibrated image without adding
    a packing or collision margin. MoveIt still decides reachability.
    """
    from geometry_msgs.msg import PoseStamped
    from luggage_planning.geometry.container_aim_utils import look_at_quaternion

    config=load_scene_tf_config(launch['resolved']['scene_tf_config'])
    corners=np.asarray(container_opening_aperture_corners_in_container(config),dtype=float)
    if corners.shape!=(4,3):raise ValueError('INITIAL_OBSERVATION_APERTURE_REQUIRED')
    normal,_,vertical=container_opening_axes_in_container(config)
    xyz,rpy=world_transform(config,'container_link')
    rotation=Rotation.from_euler('xyz',rpy)
    corners_world=rotation.apply(corners)+xyz
    center_world=corners_world.mean(axis=0)
    outward=rotation.apply(normal)
    aim=look_at_quaternion(center_world+outward,center_world,up=rotation.apply(vertical).tolist())
    optical_rotation=Rotation.from_quat(aim)
    offsets=optical_rotation.inv().apply(corners_world-center_world)
    fx,fy,cx,cy=intrinsics.k[0],intrinsics.k[4],intrinsics.k[2],intrinsics.k[5]
    half_u=min(cx,intrinsics.width-1-cx)
    half_v=min(cy,intrinsics.height-1-cy)
    if not all(math.isfinite(v) and v>0 for v in (fx,fy,half_u,half_v)):
        raise ValueError('INITIAL_OBSERVATION_INTRINSICS_INVALID')
    distance=max(float(np.max(abs(offsets[:,0])))*fx/half_u,
                 float(np.max(abs(offsets[:,1])))*fy/half_v)
    pose=PoseStamped()
    pose.header.frame_id='world'
    pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,center_world+outward*distance)
    pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=aim
    return pose


def aperture_joint_values(host, joint_names, *, initialization=None, scene=None, deadline=None):
    """Refine a measured-state hint, make one native IK call, then gate a route."""
    from moveit_msgs.srv import GetPositionIK
    model = StartupViewJointModel.load(host.args.run_dir, host.launch['model_sha256'])
    measured_seed = copy.deepcopy(host.joint)
    intrinsics = copy.deepcopy(host.images['info'])
    named_positions(measured_seed, joint_names)
    host.record('startup_view_measured_joints', measured_seed)
    host.record('startup_view_camera_info',intrinsics)
    request=GetPositionIK.Request()
    request.ik_request.group_name='elfin_arm'
    request.ik_request.ik_link_name='camera_depth_optical_frame'
    request.ik_request.pose_stamped=aperture_camera_pose(host.launch,intrinsics)
    request.ik_request.robot_state.joint_state=copy.deepcopy(measured_seed)
    request.ik_request.avoid_collisions=True
    target = request.ik_request.pose_stamped
    if target.header.frame_id != 'world':
        raise ValueError('INITIAL_OBSERVATION_IK_TARGET_FRAME_INVALID')
    # Refine from the actual state before the sole native IK call. A winding
    # adjustment after IK cannot change physical self-occlusion. This hint
    # remains subject to native collision checks and the guarded full route.
    refinement_began = time.monotonic()
    budget_s = 10. if deadline is None else min(10., max(0., deadline-refinement_began))
    try:
        selector = select_startup_intent
        extra = dict(policy=getattr(host.args, 'map_initialization', DEFAULT_MAP_INITIALIZATION))
        from luggage_sim_runtime.entry_survey import EntryViewContext
        if isinstance(initialization, EntryViewContext):
            from luggage_sim_runtime.entry_view_intent import select_entry_intent
            selector, extra = select_entry_intent, {}
        elif getattr(initialization, 'target_keys', None) is not None:
            from luggage_planning.joint_operation.container_view_intent import select_container_intent
            selector, extra = select_container_intent, {}
        target, refined, refinement, _ = selector(
            launch=host.launch, **extra,
            context=initialization, scene=scene, model=model, intrinsics=intrinsics,
            joint_names=joint_names, measured=measured_seed, baseline=target,
            deadline=refinement_began+budget_s, clock=time.monotonic,
            record=lambda detail: host.record('startup_view_intent.json', json.dumps(detail).encode()))
    except RuntimeError as exc:
        if str(exc) == 'INITIAL_OBSERVATION_IK_BUDGET_EXHAUSTED':
            host.record('startup_view_seed_refinement.json', json.dumps(dict(
                status='budget_exhausted', elapsed_s=time.monotonic()-refinement_began,
                native_ik_budget_s=0.)).encode())
        raise
    request.ik_request.pose_stamped = target
    refinement['elapsed_s'] = time.monotonic() - refinement_began
    if refined is not None:
        hint = dict(zip(joint_names, refined))
        state = request.ik_request.robot_state.joint_state
        state.position = [hint.get(name, value) for name, value in zip(state.name, state.position)]
    remaining_s = budget_s - (time.monotonic() - refinement_began)
    refinement['native_ik_budget_s'] = max(0., remaining_s)
    host.record('startup_view_seed_refinement.json', json.dumps(refinement).encode())
    if remaining_s <= 0:
        raise RuntimeError('INITIAL_OBSERVATION_IK_BUDGET_EXHAUSTED')
    # Share the existing allowance; do not grant another ten seconds after
    # local refinement or introduce a native IK retry.
    seconds, nanoseconds = divmod(max(1, int(remaining_s * 1_000_000_000)), 1_000_000_000)
    request.ik_request.timeout.sec = seconds
    request.ik_request.timeout.nanosec = nanoseconds
    began = time.monotonic()
    # Entry survey has a wider motion allowance, but a slow IK reply must not
    # inherit that allowance after consuming its ten-second computation slice.
    native_deadline = refinement_began+budget_s if isinstance(initialization, EntryViewContext) else deadline
    solution=host.call(host.view_ik,request,'startup_view_ik',
        **({} if native_deadline is None else dict(deadline=native_deadline)))
    ik_elapsed = time.monotonic() - began
    if solution.error_code.val!=1:
        raise RuntimeError('INITIAL_OBSERVATION_IK_REFUSED:'+str(solution.error_code.val))
    began = time.monotonic()
    selected, detail = model.select(joint_names, measured_seed, solution.solution.joint_state)
    detail['seed_refinement_status'] = refinement['status']
    detail['seed_refinement_elapsed_s'] = refinement['elapsed_s']
    detail['ik_elapsed_s'] = ik_elapsed
    detail['selection_elapsed_s'] = time.monotonic() - began
    detail['refined_hint'] = list(refined) if refined is not None else None
    detail['actual_observation_gain'] = 'not_evaluated'
    if refined is not None:
        # Native IK may select a different physical branch despite an exact
        # seed. Only diagnose that difference; do not bypass its admission.
        native = np.array(named_positions(solution.solution.joint_state, joint_names))
        difference = np.arctan2(np.sin(native-refined), np.cos(native-refined))
        detail['native_hint_joint_difference_mod_2pi_rad'] = difference.tolist()
    host.record('startup_view_joint_selection.json', json.dumps(detail).encode())
    return selected
