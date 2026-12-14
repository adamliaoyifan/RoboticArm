"""Bounded post-release camera views using existing native IK/path/check ports.

No new planner or map writer. Default views target top coverage within the same three-motion cap; only fresh sensor O can finish adoption.
Side prediction is a view hint, never an occupancy write. Controller transport and motion ownership
are the complete operation's existing ones; unresolved transport retains them.
"""
import hashlib
import json
import time
import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_planning.geometry.geometry_view_generator import generate_interior_downward_views
from luggage_planning.geometry.interior_view_scorer import CameraIntrinsics
from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS,JointKnot,OperationLeg
from luggage_planning.joint_operation.ik import NativeSnapshotIKPort
from luggage_planning.joint_operation.polyline_timing import time_parameterize_joint_polyline
from luggage_planning.joint_operation.release_coverage import (
    projected_missing_columns, projected_missing_mask_camera,
    projected_missing_mask_lidar, camera_aimed_at_missing)
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.joint_operation.release_side_views import missing_side_samples, visible_side_samples


def carry_lidar_views(ports, targets, tool_from_camera, tool_from_lidar, tried):
    """Propose above-top scanner poses from the last carry, without reusing motion authority."""
    if not len(targets):
        return []
    highest=max(point[2] for point in targets)
    proposals=[]
    for index,knot in enumerate(ports.plan.legs[3].knots):
        name=f'carry_lidar_{index}'
        if name in tried:
            continue
        tool=Transform.from_matrix(ports.model.urdf.tcp(knot.positions,ports.model.path))
        lidar=tool.compose(tool_from_lidar)
        if ports.container.inverse().compose(lidar).translation[2] <= highest:
            continue
        count=int(np.count_nonzero(projected_missing_mask_lidar(targets,ports.container,lidar)))
        if count:
            proposals.append((count,name,tool.compose(tool_from_camera),knot.positions))
    return proposals


def wrist_lidar_view(ports, targets, tool_from_camera, tool_from_lidar, tried, best_count, *, current=None):
    """After a failed approach, first try a short turn from the measured wrist."""
    if not len(targets) or best_count >= len(targets):
        return None
    model = ports.model
    center = np.mean(targets, axis=0)
    highest = max(point[2] for point in targets)
    container_from_world = ports.container.inverse()
    best = None
    best_score = 0.

    def consider(index, positions, rolls):
        nonlocal best, best_score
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
                position = container_from_world.compose(lidar).translation
                if position[2] <= highest:
                    continue
                count = int(np.count_nonzero(projected_missing_mask_lidar(targets, ports.container, lidar)))
                if count <= best_count:
                    continue
                # Near-horizontal rays overestimate visibility of a top face.
                offset = position - center
                score = count * offset[2] / np.linalg.norm(offset)
                if score > best_score:
                    best_score = score
                    best = count, name, tool.compose(tool_from_camera), tuple(q)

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


class PostPlaceExplorer:
    def __init__(self,node,ports,motion,*,max_views,refresh_attempts,settled,checkpoint,record,
                 completion_policy="top_fresh", postprocess_backend="off",
                 map_sources="rgbd", lidar_frame="livox_frame"):
        if completion_policy not in ("top_fresh", "legacy_sides"):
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
        request=ports.native.service.Request(request_id=leg.trajectory_request_id,
            scene_revision=ports.revision,
            route_digest=hashlib.sha256(json.dumps(leg.trajectory_record(),sort_keys=True).encode()).hexdigest(),
            scene_digest=hashlib.sha256(serialize_message(scene)).hexdigest(),load_state_scenes=[scene],
            max_sample_dt_ns=float(MAX_CERT_SAMPLE_DT_NS),max_sample_step_m=.01,
            joint_velocity_limits=list(ports.native.velocity_limits),
            joint_acceleration_limits=list(ports.native.acceleration_limits),distance_stride=2**30,
            budget_s=min(30.,max(0.,deadline-time.monotonic())))
        wire=_wire_leg(leg);wire.load_state_index=0;wire.carrying=False
        if wire.n_samples>ports.native.max_samples:raise ValueError('EXPLORATION_SAMPLE_CAP')
        request.legs=[wire]
        response=ports.rpc.call(ports.native.client,request,deadline,'explore_native')
        return request,response

    def move(self,leg,spans=()):
        ports=self.ports
        receipt = None
        certified_scene = None
        if self.postprocessor is not None and spans:
            from luggage_planning.joint_operation.certification import _valid_response
            certified_scene = ports.snapshot.scene_cdr
            receipt = self.certify(leg)
            reason = _valid_response(receipt[1],receipt[0],ports.model.model_sha256)
            if reason:raise ValueError(reason)
            def certify_candidate(candidate,limit):
                proposed = self.certify(candidate,limit)
                return None if _valid_response(proposed[1],proposed[0],ports.model.model_sha256) else proposed
            result = self.postprocessor.improve(leg,receipt,spans,
                operation_id=ports.plan.identity.request_id, scene_cdr=certified_scene,
                velocity_limit=min(ports.native.velocity_limits),
                acceleration_limit=min(ports.native.acceleration_limits),
                deadline=ports.deadline, cancelled=ports.cancelled,
                current=lambda:ports.snapshot.scene_cdr==certified_scene and
                    ports.source_current(ports.snapshot,ports.geometry), certify=certify_candidate)
            self.record('explore_postprocess.json',json.dumps(dict(reason=result.reason,
                adopted=result.adopted,elapsed_s=result.elapsed_s,
                remaining_s=self.postprocessor.budget.remaining_s)).encode())
            if result.trajectory is None:raise ValueError('POSTPROCESS_INPUT_INVALID_OR_STOPPED')
            leg, receipt = result.trajectory, result.certificate
        def validate_current(current_leg):
            # The executor still checks exact wire/response identity and fresh
            # source before and after this callback. Refresh discards this pair.
            if receipt is not None and ports.snapshot.scene_cdr==certified_scene and current_leg==leg:
                return receipt
            return self.certify(current_leg)
        for attempt in range(self.refresh_attempts):
            outcome=self.motion.execute_observation(leg,model_sha256=ports.model.model_sha256,
                validate_current=validate_current,
                source_current=lambda:ports.source_current(ports.snapshot,ports.geometry),
                read_joints=ports.joints,deadline=ports.deadline,cancelled=ports.cancelled)
            self.record('explore_motion_outcome.json',json.dumps(dict(attempt=attempt,
                success=outcome.success,terminal=outcome.terminal,submitted=outcome.submitted,
                reason=outcome.reason)).encode())
            if not outcome.terminal:raise ValueError('EXPLORATION_MOTION_UNRESOLVED:'+outcome.reason)
            if (not outcome.submitted and ports.retryable_change and attempt+1<self.refresh_attempts
                    and not ports.cancelled() and time.monotonic()<ports.deadline):
                ports.capture();continue
            return outcome.success
        return False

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
        tried=set();executed=0;captured=initial
        carry_attempts=0;carry_executed=False
        while executed<self.max_views and not ports.cancelled() and time.monotonic()<ports.deadline:
            accepted,_=ports.observed_target(captured)
            coverage=ports.last_release_coverage
            self.record('explore_coverage.json',json.dumps(coverage).encode())
            fresh=(captured.source.last_integrated_stamp_ns>=settled_stamp
                   and captured.source.last_integrated_stamp_ns>ports.release_stamp_ns)
            # Do not require camera calibration or side reconstruction to accept
            # an already fresh top observation. Neither is an admission gate.
            receipt.update(top_accepted=accepted, settled_stamp_ns=settled_stamp,
                last_integrated_stamp_ns=captured.source.last_integrated_stamp_ns,
                coverage=coverage, source=dict(vars(captured.source)))
            if ports.cancelled():raise ValueError('POST_PLACE_CANCELLED')
            if time.monotonic()>=ports.deadline:raise ValueError('POST_PLACE_DEADLINE')
            if self.completion_policy == 'top_fresh' and accepted:
                if fresh:
                    receipt['exit_reason'] = 'TOP_ACCEPTED_FRESH'
                    return captured
                # No motion solely to replace a stale accepted snapshot.
                for _ in range(3):
                    if ports.cancelled() or time.monotonic() >= ports.deadline:
                        break
                    captured = ports.capture()
                    accepted,_ = ports.observed_target(captured)
                    fresh = (captured.source.last_integrated_stamp_ns >= settled_stamp
                             and captured.source.last_integrated_stamp_ns > ports.release_stamp_ns)
                    if fresh or not accepted:
                        break
                if accepted and not fresh:
                    raise ValueError('POST_PLACE_FRESH_OBSERVATION_UNAVAILABLE')
                continue
            if self.completion_policy == 'legacy_sides':
                side_points, side_normals = self.side_samples(captured)
                receipt.update(remaining_side_samples=len(side_points), side_samples_evaluated=True)
                if accepted and fresh and not len(side_points):
                    receipt['exit_reason'] = 'LEGACY_COVERAGE_COMPLETE'
                    return captured
            else:
                side_points, side_normals = np.empty((0,3)), np.empty((0,3))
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
                views=[view for view in generate_interior_downward_views(self.config) if view['valid_geometry']]
                camera_ready = True
            current_joints = ports.joints().positions
            current_tool=Transform.from_matrix(ports.model.urdf.tcp(current_joints,ports.model.path))
            current_camera=current_tool.compose(tool_from_camera)
            ranked=[]
            for view in views:
                if view['name'] in tried:continue
                camera=world_from_base.compose(Transform(tuple(view['camera_xyz']),tuple(view['orientation_quat'])))
                camera_container=ports.container.inverse().compose(camera).translation
                visible=visible_side_samples(side_points,side_normals,camera_container)
                targets=(coverage['missing_points_container'] if not accepted else visible)
                if not len(targets):continue
                camera=camera_aimed_at_missing(camera.translation,targets,ports.container)
                if map_sources == 'lidar':
                    world_from_lidar=camera.compose(tool_from_camera.inverse()).compose(tool_from_lidar)
                    count=int(np.count_nonzero(projected_missing_mask_lidar(targets,ports.container,world_from_lidar)))
                elif map_sources == 'rgbd_lidar':
                    world_from_lidar=camera.compose(tool_from_camera.inverse()).compose(tool_from_lidar)
                    mask=(projected_missing_mask_camera(targets,ports.container,camera,intrinsics)
                          | projected_missing_mask_lidar(targets,ports.container,world_from_lidar))
                    count=int(np.count_nonzero(mask))
                else:
                    count=projected_missing_columns(targets,ports.container,camera,intrinsics)
                distance=float(np.linalg.norm(np.asarray(camera.translation)-current_camera.translation))
                ranked.append((-count,distance,view['name'],camera))
            # An interior camera aimed upwards can project all missing
            # columns while the actual top is occluded. Prefer a measured
            # approach from above, then fall back to the configured views.
            carry_seeds={}
            if (map_sources=='lidar' and self.completion_policy=='top_fresh'
                    and not accepted and carry_attempts<self.max_views):
                missing = coverage['missing_points_container']
                proposals = carry_lidar_views(ports, missing, tool_from_camera, tool_from_lidar, tried)
                best_count = max((row[0] for row in proposals), default=0)
                deficit = coverage['expected_columns'] * coverage['min_observed_ratio'] - coverage['matched_columns']
                # Adjacent carry knots often share the same blocked approach.
                # Reserve one retry for a local turn that could close the deficit.
                local = None
                if carry_attempts == 1 and not carry_executed:
                    local = wrist_lidar_view(
                        ports, missing, tool_from_camera, tool_from_lidar, tried,
                        max(0, int(np.ceil(deficit)) - 1), current=current_joints)
                if local is not None:
                    proposals = [local]
                elif best_count < deficit:
                    wrist = wrist_lidar_view(
                        ports, missing, tool_from_camera, tool_from_lidar, tried, best_count)
                    if wrist is not None:
                        proposals.append(wrist)
                for count,name,camera,seed in proposals:
                    distance=float(np.linalg.norm(np.asarray(camera.translation)-current_camera.translation))
                    carry_seeds[name]=seed
                    ranked.append((-count,distance,name,camera))
                # The from-above carry poses stay the sole candidates until
                # one has executed and been measured; afterwards configured
                # views compete on the shared projection count again.
                if carry_seeds and not carry_executed:
                    ranked=[row for row in ranked if row[2] in carry_seeds]
            self.record('explore_view_ranking.json',json.dumps([dict(name=row[2],
                projected_missing_columns=-row[0],camera_distance_m=row[1],world_from_camera=row[3].__dict__)
                for row in sorted(ranked,key=lambda row:row[:3])]).encode())
            if not ranked:break
            count,distance,name,camera=min(ranked,key=lambda row:row[:3]);tried.add(name)
            if count==0:break
            ports.capture();snapshot=ports.snapshot;start=ports.joints().positions
            target=camera.compose(tool_from_camera.inverse());request_id=ports.plan.identity.request_id+':explore:'+name
            seeds=(start,ports.plan.legs[3].knots[-1].positions)
            if name in carry_seeds:
                carry_attempts+=1
                seeds=(carry_seeds[name],start)
            solution=None
            for seed in seeds:
                result=self.ik.refine(snapshot,target,seed,request_id=request_id,
                    deadline=ports.deadline,cancelled=ports.cancelled)
                if result.success:solution=result.joints;break
            if solution is None:continue
            path=self.connection.connect(snapshot,start,solution,request_id=request_id,
                deadline=ports.deadline,cancelled=ports.cancelled)
            if not path.success:continue
            rows,timing=time_parameterize_joint_polyline(path.positions,self.velocity_scale,self.acceleration_scale)
            if timing.duration>=ports.deadline-time.monotonic():continue
            knots=tuple(JointKnot(tuple(q),tuple(v),tuple(a),(),round(t*1e9))
                for q,v,a,t in zip(rows,timing.velocities_rad,timing.accelerations_rad,timing.times_s))
            leg=OperationLeg('post_place_explore','retreat',request_id,ports.revision,
                ports.joints().stamp_ns,OPERATION_JOINTS,knots)
            self.checkpoint('post_place_explore:'+name)
            if not self.move(leg,path.constraint_spans):continue
            executed+=1;receipt['executed_views']=executed;settled_stamp=self.settled()
            if name in carry_seeds:carry_executed=True
            # Bounded integrations, not synthetic free cells or guessed waits.
            # Every capture contains several actual sensor updates in this cell.
            for capture_index in range(3):
                captured=ports.capture()
                if (captured.source.last_integrated_stamp_ns>=settled_stamp
                        and captured.source.last_integrated_stamp_ns>ports.release_stamp_ns):
                    accepted,_=ports.observed_target(captured)
                    self.record('explore_view_observation.json',json.dumps(dict(view=name,
                        capture_index=capture_index,source=captured.source.__dict__,
                        coverage=ports.last_release_coverage)).encode())
                    break  # Rerank using this actual map; do not reuse predicted visibility.
        accepted,_=ports.observed_target(captured)
        receipt.update(top_accepted=accepted, settled_stamp_ns=settled_stamp,
            coverage=ports.last_release_coverage, source=dict(vars(captured.source)),
            last_integrated_stamp_ns=captured.source.last_integrated_stamp_ns)
        if ports.cancelled():raise ValueError('POST_PLACE_CANCELLED')
        if time.monotonic()>=ports.deadline:raise ValueError('POST_PLACE_DEADLINE')
        if (accepted and captured.source.last_integrated_stamp_ns>=settled_stamp
                and captured.source.last_integrated_stamp_ns>ports.release_stamp_ns):
            receipt['exit_reason']='TOP_ACCEPTED_FRESH'
            return captured
        raise ValueError('BOUNDED_POST_PLACE_VIEWS_EXHAUSTED')

    def side_samples(self,captured):
        target=self.ports.container.inverse().compose(self.ports.plan.world_from_settled_box)
        return missing_side_samples(captured.volume,target,self.ports.geometry.measured_dimensions_wdh)
