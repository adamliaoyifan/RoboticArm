"""Bounded post-release camera views using existing native IK/path/check ports.

No new planner or map writer. Default views target top coverage within the same three-motion cap; only fresh sensor O can finish adoption.
Side prediction is a view hint, never an occupancy write. Controller transport and motion ownership
are the complete operation's existing ones; unresolved transport retains them.
"""
from dataclasses import dataclass
import hashlib
import json
import math
import time
import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import container_opening_dimensions, load_scene_tf_config
from luggage_planning.geometry.geometry_view_generator import generate_interior_downward_views
from luggage_planning.geometry.interior_view_scorer import CameraIntrinsics
from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.connection import ConnectionSpan, NativeSnapshotConnectionPort
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS,JointKnot,OperationLeg
from luggage_planning.joint_operation.ik import NativeSnapshotIKPort
from luggage_planning.joint_operation.polyline_timing import time_parameterize_joint_polyline
from luggage_planning.joint_operation.release_coverage import (
    projected_missing_columns, projected_missing_mask_camera,
    projected_missing_mask_lidar, camera_aimed_at_missing)
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.placement_prior.contracts import Transform
from .exploration_clearance import ClearanceRefused, proposal_snapshot
from .trajectory_quality import EXPLORE_QUALITY_LIMITS, validate_and_measure_trajectory_quality


def _scanner_clearance_z_container(ports, targets):
    highest = max(point[2] for point in targets)
    nominal = getattr(ports, 'last_release_coverage', {}).get('nominal_missing_max_z_container')
    return highest if nominal is None else max(highest, nominal)


@dataclass(frozen=True)
class _View:
    name: str
    camera: Transform
    count: int
    score: float
    seed: tuple = ()

    def distance_from(self, camera):
        return math.dist(self.camera.translation, camera.translation)

    def final_rank(self, required_deficit, current_camera):
        distance = self.distance_from(current_camera) if current_camera is not None else 0.
        return self.count < required_deficit, -self.score, distance, self.name


def _lidar_projection(targets, container, scanner, highest_z_container):
    """Count cone hits and weight each by its downward incidence on the top."""
    origin = container.inverse().compose(scanner).translation
    if origin[2] <= highest_z_container:
        return 0, 0.
    targets = np.asarray(targets, dtype=float)
    mask = projected_missing_mask_lidar(targets, container, scanner)
    rays = origin - targets[mask]
    # O compares dz/range with 75% of each column's historical best. That
    # history is private, so rank by the cosine without an absolute cutoff.
    return len(rays), float(np.sum(rays[:, 2] / np.linalg.norm(rays, axis=1)))


def _interior_views(config, ports, world_from_base, tool_from_camera, tool_from_lidar):
    views = generate_interior_downward_views(config)
    targets = ports.last_release_coverage['missing_points_container']
    if tool_from_lidar and views and len(targets):
        # The camera grid defaults to the aperture centre. Allow for the
        # scanner offset in any aim direction, then recheck the actual pose.
        camera_z_base = views[0]['camera_xyz'][2]
        base_from_container = world_from_base.inverse().compose(ports.container)
        top_z_base = base_from_container.translation[2] + _scanner_clearance_z_container(ports, targets)
        offset_m = math.dist(tool_from_camera.translation, tool_from_lidar.translation)
        if camera_z_base <= top_z_base + offset_m:
            _, height = container_opening_dimensions(config)
            views = generate_interior_downward_views(config, camera_z=camera_z_base + height/4)
    return [view for view in views if view['valid_geometry']]


def _probe_in_reach(model, world_from_tool):
    """Screen the aimed flange against both S20 shoulder and wrist branches."""
    urdf, path = model.urdf, model.path
    zero = (0.,)*6
    world_from_joint1 = urdf.tcp(zero, path[:path.index(OPERATION_JOINTS[0]) + 1])
    flange_from_tool = urdf.tcp(zero, path[path.index(OPERATION_JOINTS[-1]) + 1:])
    flange = (Transform.from_matrix(world_from_joint1).inverse().compose(world_from_tool)
              .compose(Transform.from_matrix(flange_from_tool).inverse()))
    position = np.asarray(flange.translation)
    axis6 = Rotation.from_quat(flange.quaternion_xyzw).as_matrix()[:, 2]
    j2, j3, j4, j5, j6 = (urdf.joints[name]['xyz'] for name in OPERATION_JOINTS[1:])
    # Parallel axes 2-4 put the flange in a plane offset from joint 1.
    # The two horizontal normals satisfying dot(position, normal) = offset
    # cover both shoulder configurations.
    offset = -j2[1] + j3[2] + j5[2]
    reach = abs(j3[0]) + abs(j4[0]) + model.position_tolerance_m
    if np.linalg.norm(position) > math.hypot(offset, reach + abs(j6[2])):
        return False
    x, y, _ = position
    radius = math.hypot(x, y)
    if radius <= abs(offset):
        return radius + model.position_tolerance_m >= abs(offset)
    yaw = math.atan2(y, x)
    delta = math.acos(offset / radius)
    for angle in (yaw - delta, yaw + delta):
        normal = np.array([math.cos(angle), math.sin(angle), 0.])
        # The final wrist offset runs along axis 5, perpendicular to both
        # the plane normal and axis 6. Leave singular wrists to native IK.
        axis5 = np.cross(normal, axis6)
        length = np.linalg.norm(axis5)
        if length <= math.sin(model.orientation_tolerance_rad):
            return True
        arm = position - offset * normal
        wrist = j6[2] * axis5 / length
        if min(np.linalg.norm(arm - wrist), np.linalg.norm(arm + wrist)) <= reach:
            return True
    return False


def is_distinct_scanner_pose(candidate, measured_poses, min_translation_m=.15, min_rotation_deg=15.):
    """Each settled view must differ in position or orientation, ignoring quaternion sign."""
    for pose in measured_poses:
        if math.dist(candidate.translation, pose.translation) >= min_translation_m:
            continue
        dot = abs(np.dot(candidate.quaternion_xyzw, pose.quaternion_xyzw))
        angle = math.degrees(2 * math.acos(min(1., dot)))
        # Keep exact 15 degree wrist increments despite FK roundoff.
        if angle + 1e-10 < min_rotation_deg:
            return False
    return True


def carry_lidar_views(ports, targets, tool_from_camera, tool_from_lidar, tried, *, measured_poses=()):
    """Propose above-top scanner poses from the last carry, without reusing motion authority."""
    if not len(targets):
        return []
    highest = _scanner_clearance_z_container(ports, targets)
    proposals=[]
    for index,knot in enumerate(ports.plan.legs[3].knots):
        name=f'carry_lidar_{index}'
        if name in tried:
            continue
        tool=Transform.from_matrix(ports.model.urdf.tcp(knot.positions,ports.model.path))
        lidar=tool.compose(tool_from_lidar)
        if not is_distinct_scanner_pose(lidar, measured_poses):
            continue
        count, score = _lidar_projection(targets, ports.container, lidar, highest)
        if count:
            proposals.append(_View(name, tool.compose(tool_from_camera), count, score, knot.positions))
    return proposals


def wrist_lidar_view(ports, targets, tool_from_camera, tool_from_lidar, tried, best_count, *,
                     current=None, measured_poses=(), required_deficit=None, current_camera=None):
    """After a failed approach, first try a short turn from the measured wrist."""
    if not len(targets) or best_count >= len(targets):
        return None
    if current is not None and any(name.startswith('wrist_lidar_current_') for name in tried):
        return None
    model = ports.model
    highest = _scanner_clearance_z_container(ports, targets)
    best = best_key = None

    def consider(index, positions, rolls):
        nonlocal best, best_key
        for roll in rolls:
            for tilt in (0, -45, 45):
                name = f'wrist_lidar_{index}_{tilt}_{roll}'
                if (not roll and not tilt) or name in tried:
                    continue
                q = np.array(positions, dtype=float)
                q[4:] += np.deg2rad((tilt, roll))
                if any(not model.urdf.joints[j]['lower'] <= angle <= model.urdf.joints[j]['upper']
                       for j, angle in zip(OPERATION_JOINTS[4:], q[4:])):
                    continue
                tool = Transform.from_matrix(model.urdf.tcp(q, model.path))
                lidar = tool.compose(tool_from_lidar)
                if not is_distinct_scanner_pose(lidar, measured_poses):
                    continue
                count, score = _lidar_projection(targets, ports.container, lidar, highest)
                if count <= best_count:
                    continue
                view = _View(name, tool.compose(tool_from_camera), count, score, tuple(q))
                key = (view.final_rank(required_deficit, current_camera)
                       if required_deficit is not None else (-score,))
                if best is None or key < best_key:
                    best, best_key = view, key

    if current is not None:
        # Keep joints 1-4 fixed and limit each wrist delta to 45 degrees.
        consider('current', current, (0, -15, 15, -30, 30, -45, 45))
        return best

    last = None
    sampled = 0
    for index, knot in enumerate(reversed(ports.plan.legs[3].knots)):
        origin = model.urdf.tcp(knot.positions, model.path)[:3, 3]
        if last is not None and np.linalg.norm(origin - last) < .15:
            continue
        if sampled == 6:
            break
        sampled += 1
        last = origin
        # Keep the first four arm joints fixed. Choose the half-turn
        # towards zero so that equivalent rotations are not tried twice.
        half_turn = -180 if knot.positions[5] > 0 else 180
        consider(index, knot.positions, (0, -90, 90, half_turn))
    return best


def _required_additional_columns(expected, matched, min_observed_ratio):
    """Match release_coverage's division even when the product rounds up."""
    additional = max(0, math.floor(expected * min_observed_ratio) - matched)
    while matched + additional < expected and (matched + additional) / expected < min_observed_ratio:
        additional += 1
    return additional


def _coverage_deficit(coverage):
    return _required_additional_columns(coverage['expected_columns'], coverage['matched_columns'],
                                        coverage['min_observed_ratio'])


def _lidar_proposals(ports, tool_from_camera, tool_from_lidar, tried, measured_poses,
                     current_joints, max_views, *, carry_attempts, carry_executed, wrist_attempts,
                     current_camera=None):
    coverage = ports.last_release_coverage
    missing = np.asarray(coverage['missing_points_container'], dtype=float)
    args = ports, missing, tool_from_camera, tool_from_lidar, tried
    if carry_attempts >= max_views and not carry_executed:
        return [], []
    carries = (carry_lidar_views(*args, measured_poses=measured_poses)
               if carry_attempts < max_views else [])
    if wrist_attempts >= max_views:
        return carries, []

    deficit = _coverage_deficit(coverage)
    remaining = max_views - len(measured_poses)

    def propose_wrist(threshold, current=None):
        return wrist_lidar_view(*args, threshold, current=current, measured_poses=measured_poses,
                                required_deficit=deficit if remaining == 1 else None,
                                current_camera=current_camera)

    wrists = []
    # After a blocked approach, prefer one short turn. After a measured
    # shortfall, let both wrist families compete even against high carry
    # projections. Prefer the full deficit, then a share of the remainder.
    if carry_executed or (carry_attempts == 1 and not wrist_attempts and not measured_poses):
        origins = (current_joints, None) if carry_executed else (current_joints,)
        thresholds = [max(0, deficit - 1)]
        if remaining > 1:
            thresholds.append(max(0, math.ceil(deficit / remaining) - 1))
        for current in origins:
            for threshold in thresholds:
                wrist = propose_wrist(threshold, current)
                if wrist is not None:
                    wrists.append(wrist)
                    break
        if wrists and not carry_executed:
            return [], wrists
    best_count = max((view.count for view in carries), default=0)
    if not wrists and best_count < deficit:
        wrist = propose_wrist(best_count)
        if wrist is not None:
            wrists.append(wrist)
    return carries, wrists


def _winding_corridor(leg, urdf):
    """Restrict only excessive joints with closely spaced raw endpoints."""
    from moveit_msgs.msg import Constraints, JointConstraint

    limits = EXPLORE_QUALITY_LIMITS
    positions = np.asarray([knot.positions for knot in leg.knots])
    steps = np.abs(np.diff(positions, axis=0))
    excessive = ((steps.max(axis=0) > limits.max_joint_step_rad)
                 | (np.ptp(positions, axis=0) > limits.max_joint_excursion_rad)
                 | (steps.sum(axis=0) > limits.max_joint_travel_rad))
    constraints = Constraints()
    # Keep one raw step well inside its limit and leave the other joints
    # free for the detour. Repeated sweeps still need the final travel gate.
    width = limits.max_joint_step_rad / 4
    for index in np.flatnonzero(excessive):
        lower, upper = sorted((float(positions[0, index]), float(positions[-1, index])))
        margin = (width - (upper - lower)) / 2
        if margin <= 0:
            continue
        name = OPERATION_JOINTS[index]
        bounds = urdf.joints[name]
        low = max(bounds['lower'], lower - margin)
        high = min(bounds['upper'], upper + margin)
        if not low < lower <= upper < high:
            continue
        center = (low + high) / 2
        constraints.joint_constraints.append(JointConstraint(
            joint_name=name, position=center, tolerance_below=center-low,
            tolerance_above=high-center, weight=1.))
    return constraints if constraints.joint_constraints else None


def fresh_observation(ports, settled_stamp_ns, previous, *, initial=None, record):
    """One bounded reader per settled view. Receipts only wake a coherent read."""
    from luggage_mapping.source import source_lifecycle_progress

    started = time.monotonic()
    end = min(ports.deadline, started + 20.)
    required = max(settled_stamp_ns, ports.release_stamp_ns + 1)
    count = 0
    hint = None
    after = previous.observed_revision
    history = []
    captured = initial

    def live():
        if ports.cancelled():
            raise ValueError('POST_PLACE_CANCELLED')
        now = time.monotonic()
        if now >= ports.deadline:
            raise ValueError('POST_PLACE_DEADLINE')
        if now >= end:
            raise ValueError('POST_PLACE_FRESH_OBSERVATION_UNAVAILABLE')
        return now

    try:
        while count < 3:
            live()
            if captured is None:
                # Lost receipts cannot consume all reads before a slow frame.
                # Reserve time for the final coherent capture itself.
                fallback = started + (end-started) * (.3, .6, .9)[count]
                wait = getattr(ports.map_port, 'wait_for_integration', None)
                while (remaining := fallback-live()) > 0:
                    duration = min(.05, remaining)
                    if wait is None:
                        time.sleep(duration)
                    else:
                        hint = wait(previous, required, after, duration)
                    live()
                    if hint is not None:
                        after = hint.observed_revision
                        break
                live()
                captured = ports.capture(deadline=end, retry_lost_handle=count < 2)
                live()
            attempts = getattr(captured, 'lease_attempts', 1)
            count += attempts
            source = captured.source
            history.append(dict(source=vars(source), lease_attempts=attempts, elapsed_s=time.monotonic()-started,
                                receipt=hint.record() if hint is not None else None))
            if not source_lifecycle_progress(previous, source):
                raise ValueError('POST_PLACE_SOURCE_CHANGED')
            if source.last_integrated_stamp_ns >= required:
                return captured, count-1
            previous, after = source, max(after, source.observed_revision)
            captured = hint = None
        raise ValueError('POST_PLACE_FRESH_OBSERVATION_UNAVAILABLE')
    finally:
        record('explore_acquisitions.json', json.dumps(dict(
            release_stamp_ns=ports.release_stamp_ns, settled_stamp_ns=settled_stamp_ns,
            captures=history, elapsed_s=time.monotonic()-started)).encode())


class PostPlaceExplorer:
    def __init__(self,node,ports,motion,*,max_views,refresh_attempts,settled,checkpoint,record,
                 completion_policy="top_fresh", postprocess_backend="off",
                 map_sources="rgbd", lidar_frame="livox_frame"):
        if completion_policy != "top_fresh":
            raise ValueError("INVALID_POST_PLACE_COMPLETION_POLICY")
        if map_sources not in ("rgbd", "lidar", "rgbd_lidar"):
            raise ValueError("INVALID_POST_PLACE_MAP_SOURCES")
        self.completion_policy = completion_policy
        self.map_sources = map_sources
        self.lidar_frame = lidar_frame
        from sensor_msgs.msg import CameraInfo
        from rclpy.qos import qos_profile_sensor_data
        if not 1<=max_views<=3:raise ValueError('POST_PLACE_VIEW_BOUND_REQUIRED')
        self.node,self.ports,self.motion=node,ports,motion
        self.max_views,self.refresh_attempts=max_views,refresh_attempts
        self.view_reads = 0
        self.settled,self.checkpoint,self.record=settled,checkpoint,record
        self.info=None
        node.create_subscription(CameraInfo,'/luggage/preprocessed/camera/depth/camera_info',
            lambda msg:setattr(self,'info',msg),qos_profile_sensor_data)
        self.config=load_scene_tf_config(node.get_parameter('scene_tf_config').value)
        self.ik=NativeSnapshotIKPort(node,ports.model,recorder=lambda name,msg:record('explore_ik_'+name,msg),max_query_s=.5)
        self.connection=NativeSnapshotConnectionPort(node,
            recorder=lambda name,msg:record('explore_connection_'+name,msg),max_edge_s=5.)
        self.velocity_scale=float(node.get_parameter('velocity_scale').value)
        self.acceleration_scale=float(node.get_parameter('acceleration_scale').value)
        self.postprocessor = None
        if postprocess_backend != 'off':
            import tempfile
            from ament_index_python.packages import get_package_prefix
            from luggage_planning.trajectory_postprocess.native_worker import NativePostprocessWorker
            from luggage_planning.trajectory_postprocess.observation import ObservationPostprocessor
            worker = NativePostprocessWorker(
                get_package_prefix('luggage_planning')+'/lib/luggage_planning/trajectory_postprocess_worker',
                scratch_directory=tempfile.gettempdir(),
                recorder=lambda name,data:record('explore_'+name,data), backend=postprocess_backend)
            self.postprocessor = ObservationPostprocessor(worker,
                node.get_parameter('robot_description').value,
                node.get_parameter('robot_description_semantic').value)

    def camera_geometry(self):
        info=self.info
        if info is None or info.header.frame_id!='camera_depth_optical_frame':
            raise ValueError('POST_PLACE_CALIBRATED_CAMERA_REQUIRED')
        intrinsics=CameraIntrinsics(info.width,info.height,info.k[0],info.k[4],info.k[2],info.k[5])
        model=self.ports.model;urdf=model.urdf;q=(0.,)*6
        camera_path=urdf.path_to(info.header.frame_id)
        moving=tuple(name for name in camera_path if urdf.joints[name]['type']!='fixed')
        if moving!=OPERATION_JOINTS:raise ValueError('RIGID_TOOL_CAMERA_REQUIRED')
        tool_from_camera=Transform.from_matrix(np.linalg.inv(urdf.tcp(q,model.path))@urdf.tcp(q,camera_path))
        world_from_base=Transform.from_matrix(urdf.tcp(q,urdf.path_to('elfin_base_link')))
        self.record('explore_camera_info',info)
        return intrinsics,tool_from_camera,world_from_base

    def lidar_geometry(self):
        model=self.ports.model;urdf=model.urdf;q=(0.,)*6
        lidar_frame=getattr(self,'lidar_frame','livox_frame')
        lidar_path=urdf.path_to(lidar_frame)
        moving=tuple(name for name in lidar_path if urdf.joints[name]['type']!='fixed')
        if moving!=OPERATION_JOINTS:raise ValueError('RIGID_TOOL_LIDAR_REQUIRED')
        camera_path=urdf.path_to('camera_depth_optical_frame')
        tool_inv=np.linalg.inv(urdf.tcp(q,model.path))
        tool_from_lidar=Transform.from_matrix(tool_inv@urdf.tcp(q,lidar_path))
        tool_from_camera=Transform.from_matrix(tool_inv@urdf.tcp(q,camera_path))
        world_from_base=Transform.from_matrix(urdf.tcp(q,urdf.path_to('elfin_base_link')))
        return tool_from_camera,tool_from_lidar,world_from_base

    def certify(self,leg,deadline=None):
        from moveit_msgs.msg import PlanningScene
        from rclpy.serialization import deserialize_message,serialize_message
        ports=self.ports;snapshot=ports.snapshot
        deadline = ports.deadline if deadline is None else min(deadline,ports.deadline)
        scene=deserialize_message(snapshot.scene_cdr,PlanningScene)
        if not ports.released or scene.robot_state.attached_collision_objects:
            raise ValueError('POST_PLACE_EXPLORATION_REQUIRES_EMPTY_TOOL')
        from .certification import execution_limits
        velocity, acceleration = execution_limits(ports.native.velocity_limits, ports.native.acceleration_limits)
        scene_bytes = snapshot.scene_cdr if self.motion.exploration_guard is not None else serialize_message(scene)
        request=ports.native.service.Request(request_id=leg.trajectory_request_id,
            scene_revision=ports.revision,
            route_digest=hashlib.sha256(json.dumps(leg.trajectory_record(),sort_keys=True).encode()).hexdigest(),
            scene_digest=hashlib.sha256(scene_bytes).hexdigest(),load_state_scenes=[scene],
            max_sample_dt_ns=float(MAX_CERT_SAMPLE_DT_NS),max_sample_step_m=.01,
            joint_velocity_limits=list(velocity),
            joint_acceleration_limits=list(acceleration),distance_stride=2**30,
            budget_s=min(30.,max(0.,deadline-time.monotonic())))
        wire=_wire_leg(leg);wire.load_state_index=0;wire.carrying=False
        if wire.n_samples>ports.native.max_samples:raise ValueError('EXPLORATION_SAMPLE_CAP')
        request.legs=[wire]
        response=ports.rpc.call(ports.native.client,request,deadline,'explore_native')
        return request,response

    def _check_live(self):
        if self.ports.cancelled():
            raise ValueError('POST_PLACE_CANCELLED')
        if time.monotonic() >= self.ports.deadline:
            raise ValueError('POST_PLACE_DEADLINE')

    def _reject(self, request_id, reason, minimum_m=None):
        self._check_live()
        self.record('explore_candidate_refused.json', json.dumps(dict(
            request_id=request_id, reason=reason, minimum_m=minimum_m), allow_nan=False).encode())

    def _certificates(self, leg, deadline):
        from .certification import _valid_response
        from luggage_planning.trajectory_postprocess.operation import leg_message
        self._check_live()
        ports = self.ports
        guard = self.motion.exploration_guard
        clearance = None
        if guard is not None:
            clearance = guard.prove(leg_message(leg), ports.snapshot, deadline=deadline,
                                    cancelled=ports.cancelled, record=self.record)
            if clearance is None:
                raise ValueError('EXPLORATION_CLEARANCE_REQUIRED')
        request, response = self.certify(leg, deadline)
        self._check_live()
        reason = _valid_response(response, request, ports.model.model_sha256)
        if reason:
            if reason.startswith('NATIVE_CERTIFICATION_REFUSED:') and response.result == 3:
                raise TimeoutError(reason)
            if (reason.startswith('NATIVE_CERTIFICATION_REFUSED:') and response.result == 0
                    and len(response.leg_results) == 1):
                result = response.leg_results[0]
                if (result.edge_id == leg.name and result.reason == 'COLLISION'
                        and result.contacts and not result.valid):
                    raise ClearanceRefused(-max(c.depth for c in result.contacts))
            raise ValueError(reason)
        return (request, response), clearance

    def _improve(self, leg, certificates, spans, current):
        ports = self.ports
        # The optional optimizer catches callback exceptions. A corrupt
        # certificate must still stop the operation, even on a candidate.
        fatal = None

        def certify_candidate(candidate, limit):
            nonlocal fatal
            try:
                return self._certificates(candidate, limit)
            except ClearanceRefused as error:
                self._reject(candidate.trajectory_request_id, str(error), error.minimum_m)
                return None
            except TimeoutError:
                self._check_live()
                return None
            except Exception as error:
                fatal = error
                raise

        operation_id = ports.plan.identity.request_id
        # The budget is lazy and resets on a new box. Motion still checks
        # source freshness before admitting and dispatching the incumbent.
        budget = self.postprocessor.budget
        if (budget is not None and budget.remaining_s <= 0
                and self.postprocessor.operation_id == operation_id):
            from luggage_planning.trajectory_postprocess.bounded import Improvement
            result = Improvement(leg, certificates, False, 'INSUFFICIENT_BUDGET', 0., False)
        else:
            result = self.postprocessor.improve(leg, certificates, spans,
                operation_id=operation_id, scene_cdr=ports.snapshot.scene_cdr,
                velocity_limit=min(ports.native.velocity_limits),
                acceleration_limit=min(ports.native.acceleration_limits),
                deadline=ports.deadline, cancelled=ports.cancelled,
                current=current, certify=certify_candidate)
        self.record('explore_postprocess.json', json.dumps(dict(reason=result.reason,
            adopted=result.adopted, elapsed_s=result.elapsed_s,
            remaining_s=self.postprocessor.budget.remaining_s)).encode())
        self._check_live()
        if fatal is not None:
            raise fatal
        return result

    def _connect(self, snapshot, start, goal, request_id, *, path_constraints=None):
        ports = self.ports
        self._check_live()
        path = self.connection.connect(snapshot, start, goal, request_id=request_id,
            deadline=ports.deadline, cancelled=ports.cancelled, path_constraints=path_constraints)
        self._check_live()
        if not path.success:
            refusals = ('STATE_COLLISION', 'JOINT_BOUNDS', 'NO_CONNECTION', 'DEADLINE', 'STATE_CHECK_CAP')
            if path_constraints is not None:
                refusals += ('PATH_CONSTRAINT',)
            if path.reason not in refusals:
                raise ValueError(path.reason)
            self._reject(request_id, path.reason)
            return None
        rows, timing = time_parameterize_joint_polyline(
            path.positions, self.velocity_scale, self.acceleration_scale)
        if timing.duration >= ports.deadline-time.monotonic():
            self._reject(request_id, 'POST_PLACE_INSUFFICIENT_MOTION_TIME')
            return None
        knots = tuple(JointKnot(tuple(q), tuple(v), tuple(a), (), round(t*1e9))
            for q, v, a, t in zip(rows, timing.velocities_rad, timing.accelerations_rad, timing.times_s))
        leg = OperationLeg('post_place_explore', 'retreat', request_id, ports.revision,
                           ports.joints().stamp_ns, OPERATION_JOINTS, knots)
        return leg, path.constraint_spans

    def _recover_winding(self, leg, spans, quality):
        from moveit_msgs.msg import Constraints
        from rclpy.serialization import deserialize_message

        # Only replace a single unconstrained native connection. Never drop
        # constraints or intermediate waypoints from a different path owner.
        if len(spans) != 1 or not isinstance(spans[0], ConnectionSpan):
            return None
        span = spans[0]
        if (span.start != leg.knots[0].positions or span.end != leg.knots[-1].positions
                or deserialize_message(span.constraints_cdr, Constraints) != Constraints()):
            return None
        ports = self.ports
        corridor = _winding_corridor(leg, ports.model.urdf)
        if corridor is None:
            return None
        self._check_live()
        snapshot = proposal_snapshot(ports.snapshot, ports.static_world.container_id)
        request_id = leg.trajectory_request_id + ':corridor'
        self.record('explore_corridor_recovery.json', json.dumps(dict(
            request_id=request_id, original_request_id=leg.trajectory_request_id,
            reason=quality.reason, metrics=vars(quality.metrics),
            bounds_rad={c.joint_name: [c.position-c.tolerance_below, c.position+c.tolerance_above]
                        for c in corridor.joint_constraints}), allow_nan=False).encode())
        return self._connect(snapshot, span.start, span.end, request_id, path_constraints=corridor)

    def _prepare_motion(self, leg, spans, current, *, refresh):
        ports = self.ports
        for retry in (False, True):
            # Invalid knots cannot be serialized. Defer excess motion limits
            # until the optimizer has selected its final trajectory.
            quality = validate_and_measure_trajectory_quality(
                leg, canonical_joints=OPERATION_JOINTS, limits=EXPLORE_QUALITY_LIMITS)
            if quality.metrics is None:
                self._reject(leg.trajectory_request_id, quality.reason)
                return None
            try:
                certificates = self._certificates(leg, ports.deadline)
            except ClearanceRefused as error:
                self._reject(leg.trajectory_request_id, str(error), error.minimum_m)
                return None

            if self.postprocessor is not None and spans and (not refresh or retry):
                result = self._improve(leg, certificates, spans, current)
                if result.trajectory is None:
                    if ports.retryable_change:
                        return leg, spans, None
                    raise ValueError('POSTPROCESS_INPUT_INVALID_OR_STOPPED')
                leg, certificates = result.trajectory, result.certificate
                quality = validate_and_measure_trajectory_quality(
                    leg, canonical_joints=OPERATION_JOINTS, limits=EXPLORE_QUALITY_LIMITS)
            if quality.accepted:
                return leg, spans, certificates
            self._reject(leg.trajectory_request_id, quality.reason)
            if retry or not quality.reason.startswith('EXPLORATION_EXCESSIVE_JOINT_'):
                return None
            recovered = self._recover_winding(leg, spans, quality)
            if recovered is None:
                return None
            leg, spans = recovered

    def move(self, leg, spans=()):
        ports = self.ports
        for attempt in range(self.refresh_attempts):
            self._check_live()
            if attempt:
                if self.view_reads >= 3:
                    raise ValueError('EXPLORATION_SOURCE_REFRESH_EXHAUSTED')
                self.view_reads += 1
                ports.capture()
                if self.motion.exploration_guard is not None:
                    self.record('explore_refresh_scene.cdr', ports.snapshot.scene_cdr)
                self._check_live()
            snapshot = ports.snapshot

            def current():
                if ports.snapshot is not snapshot:
                    raise ValueError('EXPLORATION_SNAPSHOT_MISMATCH')
                return ports.source_current(snapshot, ports.geometry)

            prepared = self._prepare_motion(leg, spans, current, refresh=attempt > 0)
            if prepared is None:
                return False
            leg, spans, certificates = prepared
            if certificates is None:
                continue  # Optimizer observed a retryable source change.
            native, clearance = certificates
            outcome = self.motion.execute_observation(leg, model_sha256=ports.model.model_sha256,
                validate_current=lambda _: native, source_current=current,
                snapshot=snapshot, clearance=clearance,
                read_joints=ports.joints, deadline=ports.deadline, cancelled=ports.cancelled)
            self.record('explore_motion_outcome.json', json.dumps(dict(attempt=attempt,
                success=outcome.success, terminal=outcome.terminal, submitted=outcome.submitted,
                reason=outcome.reason)).encode())
            if not outcome.terminal:
                raise ValueError('EXPLORATION_MOTION_UNRESOLVED:'+outcome.reason)
            if outcome.submitted:
                if not outcome.success:
                    raise ValueError('EXPLORATION_MOTION_FAILED:'+outcome.reason)
                return True
            if (outcome.reason not in ('CURRENT_SOURCE_REFUSED', 'CURRENT_SOURCE_CHANGED')
                    or not ports.retryable_change):
                raise ValueError('EXPLORATION_ADMISSION_FAILED:'+outcome.reason)
        raise ValueError('EXPLORATION_SOURCE_REFRESH_EXHAUSTED')

    def observe(self,initial,settled_stamp):
        """Every exit has one receipt, including early success and exceptions."""
        began = time.monotonic()
        receipt = dict(executed_views=0, top_accepted=False, remaining_side_samples=None,
            side_samples_evaluated=False, exit_reason='INCOMPLETE',
            completion_policy=self.completion_policy,
            scope='best_effort_visibility_not_admission',
            release_stamp_ns=self.ports.release_stamp_ns, settled_stamp_ns=settled_stamp)
        try:
            return self._observe(initial, settled_stamp, receipt)
        except Exception as error:
            receipt['exit_reason'] = str(error) or type(error).__name__
            raise
        finally:
            receipt['elapsed_wall_s'] = time.monotonic() - began
            self.record('explore_side_completion.json', json.dumps(receipt).encode())

    def _observe(self,initial,settled_stamp,receipt):
        ports=self.ports
        if not ports.released:raise ValueError('POST_PLACE_EXPLORATION_BEFORE_RELEASE')
        camera_ready = False
        tried=set();executed=0
        measured_poses = []
        carry_attempts = wrist_attempts = 0
        carry_executed = False
        self._check_live()
        captured, capture_index = fresh_observation(ports, settled_stamp, initial.source,
                                                    initial=initial, record=self.record)
        self.view_reads = capture_index + 1
        measured_view = None
        while True:
            self._check_live()
            accepted,_=ports.observed_target(captured)
            coverage=ports.last_release_coverage
            if measured_view is not None:
                self.record('explore_view_observation.json', json.dumps(dict(view=measured_view,
                    capture_index=capture_index, source=vars(captured.source), coverage=coverage,
                    **{scanner_frame: vars(measured_poses[-1])})).encode())
                measured_view = None
            self.record('explore_coverage.json',json.dumps(coverage).encode())
            receipt.update(top_accepted=accepted, settled_stamp_ns=settled_stamp,
                last_integrated_stamp_ns=captured.source.last_integrated_stamp_ns,
                coverage=coverage, source=dict(vars(captured.source)))
            self._check_live()
            if accepted:
                receipt['exit_reason'] = 'TOP_ACCEPTED_FRESH'
                return captured
            if executed >= self.max_views:
                break
            map_sources = getattr(self, 'map_sources', 'rgbd')
            if not camera_ready:
                if map_sources == 'lidar':
                    intrinsics = None
                    tool_from_camera,tool_from_lidar,world_from_base=self.lidar_geometry()
                elif map_sources == 'rgbd_lidar':
                    intrinsics,tool_from_camera,world_from_base=self.camera_geometry()
                    _,tool_from_lidar,_=self.lidar_geometry()
                else:
                    intrinsics,tool_from_camera,world_from_base=self.camera_geometry()
                    tool_from_lidar=None
                views = _interior_views(self.config, ports, world_from_base, tool_from_camera,
                                        tool_from_lidar if map_sources == 'lidar' else None)
                tool_from_scanner = tool_from_lidar or tool_from_camera
                scanner_frame = 'world_from_lidar' if tool_from_lidar else 'world_from_camera'
                camera_ready = True
            current_joints = ports.joints().positions
            current_tool=Transform.from_matrix(ports.model.urdf.tcp(current_joints,ports.model.path))
            current_camera=current_tool.compose(tool_from_camera)
            targets = coverage['missing_points_container']
            if not len(targets):
                break
            highest = _scanner_clearance_z_container(ports, targets)
            ranked=[]
            for view in views:
                if view['name'] in tried:continue
                camera=world_from_base.compose(Transform(tuple(view['camera_xyz']),tuple(view['orientation_quat'])))
                camera=camera_aimed_at_missing(camera.translation,targets,ports.container)
                scanner = camera
                if tool_from_lidar:
                    tool = camera.compose(tool_from_camera.inverse())
                    if map_sources == 'lidar' and not _probe_in_reach(ports.model, tool):
                        continue
                    scanner = tool.compose(tool_from_lidar)
                if not is_distinct_scanner_pose(scanner, measured_poses):
                    continue
                if map_sources == 'lidar':
                    count, score = _lidar_projection(targets, ports.container, scanner, highest)
                elif map_sources == 'rgbd_lidar':
                    mask=(projected_missing_mask_camera(targets,ports.container,camera,intrinsics)
                          | projected_missing_mask_lidar(targets,ports.container,scanner))
                    count = score = int(np.count_nonzero(mask))
                else:
                    count = score = projected_missing_columns(targets,ports.container,camera,intrinsics)
                ranked.append(_View(view['name'], camera, count, score))
            carries, wrists = [], []
            # A preferred family must not hide a proposal that could finish
            # coverage on the last measured view. Keep partial views as fallback.
            final_view = executed == self.max_views - 1
            needed = _coverage_deficit(coverage) if final_view and map_sources == 'lidar' else 1
            last_after_wrist = wrist_attempts > 0 and final_view
            resume_probes = (executed and (not carry_executed or last_after_wrist)
                             and any(view.count >= needed for view in ranked))
            if map_sources == 'lidar' and not resume_probes:
                carries, wrists = _lidar_proposals(
                    ports, tool_from_camera, tool_from_lidar, tried, measured_poses,
                    current_joints, self.max_views, carry_attempts=carry_attempts,
                    carry_executed=carry_executed, wrist_attempts=wrist_attempts,
                    current_camera=current_camera)
                if not executed and any(view.count >= needed for view in carries + wrists):
                    # Keep the initial carry preference and blocked-approach rescue.
                    ranked.clear()
                ranked.extend(carries)
                ranked.extend(wrists)

            if final_view:
                ranked.sort(key=lambda view: view.final_rank(needed, current_camera))
            else:
                ranked.sort(key=lambda view: (-view.score, -view.count,
                                              view.distance_from(current_camera), view.name))
            self.record('explore_view_ranking.json', json.dumps([dict(name=view.name,
                projected_missing_columns=view.count, score=view.score,
                camera_distance_m=view.distance_from(current_camera),
                world_from_camera=vars(view.camera)) for view in ranked]).encode())
            if not ranked or not ranked[0].count:
                break
            selected = ranked[0]
            name, camera = selected.name, selected.camera
            tried.add(name)
            self._check_live()
            snapshot = proposal_snapshot(ports.snapshot, ports.static_world.container_id)
            if self.motion.exploration_guard is not None:
                self.record('explore_proposal_scene.cdr', ports.snapshot.scene_cdr)
            self.record('explore_proposal.json', json.dumps(dict(view=name,
                pinned_scene_sha256=hashlib.sha256(ports.snapshot.scene_cdr).hexdigest(),
                proposal_scene_sha256=snapshot.scene_content_hash)).encode())
            start = ports.joints().positions
            target=camera.compose(tool_from_camera.inverse());request_id=ports.plan.identity.request_id+':explore:'+name
            seeds=(start,ports.plan.legs[3].knots[-1].positions)
            if selected in carries:
                carry_attempts+=1
                seeds=(selected.seed,start)
            elif selected in wrists:
                wrist_attempts += 1
                seeds = (selected.seed, start)
            solution=None
            for seed in seeds:
                result=self.ik.refine(snapshot,target,seed,request_id=request_id,
                    deadline=ports.deadline,cancelled=ports.cancelled)
                self._check_live()
                if result.success:solution=result.joints;break
                if not ((result.complete and result.reason == 'NO_VALID_IK')
                        or (not result.complete and result.reason == 'DEADLINE_OR_CHECK_CAP')):
                    raise ValueError(result.reason)
                self._reject(request_id, result.reason)
            if solution is None:continue
            connected = self._connect(snapshot, start, solution, request_id)
            if connected is None:
                continue
            self.checkpoint('post_place_explore:'+name)
            if not self.move(*connected):
                continue
            executed += 1
            settled_stamp = self.settled()
            settled_tool = Transform.from_matrix(ports.model.urdf.tcp(ports.joints().positions, ports.model.path))
            measured_poses.append(settled_tool.compose(tool_from_scanner))
            receipt.update(executed_views=executed, settled_stamp_ns=settled_stamp)
            if selected in carries:carry_executed=True
            captured, capture_index = fresh_observation(ports, settled_stamp, captured.source,
                                                        record=self.record)
            self.view_reads = capture_index + 1
            measured_view = name
        raise ValueError('BOUNDED_POST_PLACE_VIEWS_EXHAUSTED')
