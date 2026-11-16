"""BuildMotionSequenceV2 adapter for phased independent pickup on current O.

Owns no execution or packing state. Every call captures the same native O lease
format and complete static scene used by whole-operation planning. Attachment
is explicit, verified against the scene, and never inferred from a phase name.
"""
from dataclasses import replace
import hashlib
import math
import threading
import time

from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import world_transform
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_planning.attachment.attachment_geometry_transport import geometry_from_message
from luggage_planning.joint_operation.certification import EndpointModel, _trajectory
from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
from luggage_planning.joint_operation.geometric_check import NativeGeometricPathCheck
from luggage_planning.joint_operation.ik import NativeSnapshotIKPort
from luggage_planning.joint_operation.map_inputs import operation_map_port
from luggage_planning.joint_operation.rpc import OperationRpc
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.joint_operation.scenes import _box, _reset_payload_contacts, same_payload_object
from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.pick import transform_from_pose, candidates_for_prior
from luggage_planning.placement_prior.requests import measured_detection_view
from luggage_planning.placement_prior.snapshot import build_private_snapshot, proposal_scene_hash
from luggage_planning.pick.suction_candidate_waypoints import build_candidate_pick_segments
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.isolated_pick.planner import PickPhasePlanner


def phase_scene(snapshot, *, geometry, world_box, loaded, object_id=BOX_OBJECT_ID):
    """Only replace the explicitly owned body; preserve all other obstacles."""
    from moveit_msgs.msg import AttachedCollisionObject, PlanningScene
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_planning.joint_operation.scenes import SUCTION_TOUCH_LINKS
    scene = deserialize_message(snapshot.scene_cdr,PlanningScene)
    attached = list(scene.robot_state.attached_collision_objects)
    envelope = geometry.conservative
    expected = _box(object_id,envelope.dimensions_wdh,
        Transform(envelope.t_tcp_box_translation,envelope.t_tcp_box_quaternion_xyzw),
        'suction_contact_frame')
    if loaded:
        if (len(attached)!=1 or attached[0].object.id!=object_id
                or attached[0].link_name!='suction_contact_frame'
                or not same_payload_object(attached[0].object,expected)):
            raise ValueError('ACTUAL_ATTACHMENT_SCENE_MISMATCH')
        attached[0].touch_links = list(SUCTION_TOUCH_LINKS)
    elif attached:
        raise ValueError('UNLOADED_PHASE_HAS_ATTACHMENT')
    scene.world.collision_objects = [obj for obj in scene.world.collision_objects if obj.id!=object_id]
    if not loaded:
        # The physical resting box, not its downward-grown transport enclosure.
        scene.world.collision_objects.append(_box(object_id,geometry.measured_dimensions_wdh,world_box,'world'))
    _reset_payload_contacts(scene,object_id)
    raw = serialize_message(scene)
    return replace(snapshot,scene_cdr=raw,scene_content_hash=hashlib.sha256(raw).hexdigest(),proposal_scene_hash='')


class IsolatedPickBuildService:
    def __init__(self,node,scene_config,*,clearances,record):
        from moveit_msgs.srv import GetPlanningScene
        from uld_occ_observer.srv import GetValidity
        self.node,self.clearances,self.record = node,clearances,record
        def param(name,default):
            return node.get_parameter(name).value if node.has_parameter(name) else node.declare_parameter(name,default).value
        xml,semantic = param('robot_description',''),param('robot_description_semantic','')
        if not xml or not semantic:
            raise ValueError('EXPLICIT_FULL_MODEL_REQUIRED_FOR_ISOLATED_PICK')
        self.model = EndpointModel(xml,semantic,position_tolerance_m=.002,orientation_tolerance_rad=.02)
        xyz,rpy = world_transform(scene_config,'container_link')
        self.container = Transform(xyz,tuple(Rotation.from_euler('xyz',rpy).as_quat()))
        self.static = StaticWorldAdmission(scene_config,self.container)
        self.rpc = OperationRpc(record)
        self.map = operation_map_port(node,backend='observer',scene_config=scene_config,param=param,
            call=self.rpc.call,recorder=record)
        self.scene_client = node.create_client(GetPlanningScene,'/get_planning_scene')
        self.validity = node.create_client(GetValidity,param('observer_prefix','/uld_occ_observer')+'/get_validity')
        self.limits = load_attachment_geometry_policy(param('attachment_geometry_config',''))
        self.margin = float(param('collision_margin_m',.05))
        self.vertical_margin = float(param('vertical_collision_margin_m',self.margin))
        velocity,acceleration = float(param('velocity_scale',.2)),float(param('acceleration_scale',.1))
        vmax,amax = cartesian_joint_limits(velocity,acceleration)
        recorder = lambda port:lambda kind,value:record(port+'_'+kind,value)
        self.planner = PickPhasePlanner(self.model,
            NativeSnapshotIKPort(node,self.model,recorder=recorder('isolated_ik')),
            NativeSnapshotConnectionPort(node,recorder=recorder('isolated_connection')),
            NativeGeometricPathCheck(node,recorder=recorder('isolated_geometry')),
            NativeSinglePathCertificationPort(node,self.model,velocity_limits=(vmax,)*6,
                acceleration_limits=(amax,)*6,max_samples=50000,recorder=record),
            velocity_scale=velocity,acceleration_scale=acceleration)
        self.lock = threading.Lock()

    def _capture(self,request,deadline):
        from moveit_msgs.msg import PlanningSceneComponents
        from moveit_msgs.srv import GetPlanningScene
        from uld_occ_observer.srv import GetValidity
        validity = self.rpc.call(self.validity,GetValidity.Request(),deadline,'isolated_validity')
        captured = self.map.capture(scene_revision=request.scene_revision,request_id=request.request_id,
            expected_epoch=str(validity.epoch),expected_revision=None,deadline=deadline,require_latest=False)
        query = GetPlanningScene.Request()
        query.components.components = (PlanningSceneComponents.SCENE_SETTINGS|PlanningSceneComponents.ROBOT_STATE|
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS|PlanningSceneComponents.WORLD_OBJECT_NAMES|
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY|PlanningSceneComponents.OCTOMAP|
            PlanningSceneComponents.TRANSFORMS|PlanningSceneComponents.ALLOWED_COLLISION_MATRIX|
            PlanningSceneComponents.LINK_PADDING_AND_SCALING)
        baseline = self.static.admit(self.rpc.call(self.scene_client,query,deadline,'isolated_scene').scene)
        snapshot = build_private_snapshot(captured.surface,baseline,self.model.model_sha256,self.container,
            collision_margin_m=self.margin,vertical_collision_margin_m=self.vertical_margin,volume=captured.volume)
        return captured,baseline,snapshot,query

    def handle(self,request,response):
        if not self.lock.acquire(blocking=False):
            response.reason_code='ISOLATED_PICK_BUSY';return response
        try:
            self.record('isolated_build_request',request)
            if request.phase not in ('pick','attached_exit','retry_reverse','named_pose'):
                raise ValueError('ISOLATED_PICK_PHASE_REQUIRED')
            if not request.request_id.strip() or not request.scene_revision.strip():
                raise ValueError('REQUEST_AND_SCENE_IDENTITY_REQUIRED')
            configured = str(self.node.get_parameter('frame_scene_revision').value) if self.node.has_parameter('frame_scene_revision') else ''
            if configured and request.scene_revision!=configured:
                raise ValueError('SCENE_REVISION_MISMATCH')
            if not math.isfinite(request.budget_s) or not 0<request.budget_s<=300:
                raise ValueError('BOUNDED_PICK_PHASE_BUDGET_REQUIRED')
            deadline = time.monotonic()+request.budget_s
            if request.phase == 'named_pose':
                return self._named(request,response,deadline)
            detection = measured_detection_view(request.pick)
            candidates_for_prior(detection)  # Validate observation/contact identities.
            selected = [c for c in detection.candidates if c.candidate_id==request.suction_candidate_id]
            if len(selected)!=1:
                raise ValueError('EXPLICIT_MEASURED_CANDIDATE_REQUIRED')
            segments = build_candidate_pick_segments(selected[0],pick_clearances=self.clearances(),
                detection_yaw=detection.detection_yaw,yaw_valid=detection.yaw_valid)
            world_box = Transform(detection.box_xyz,detection.box_quat)
            tool_box = transform_from_pose(next(s for s in segments if s.name=='attach').target_pose).inverse().compose(world_box)
            loaded = request.phase=='attached_exit'
            geometry = geometry_from_message(request.geometry) if loaded else freeze_geometry(
                detection.box_size,tool_box.translation,tool_box.quaternion_xyzw,self.limits)
            if tuple(geometry.measured_dimensions_wdh)!=tuple(detection.box_size):
                raise ValueError('ATTACHMENT_MEASUREMENT_MISMATCH')
            if request.phase=='pick':
                segments = segments[:3]
            else:
                from luggage_planning.motion.motion_frame_adapters import record_from_message, segment_namespace
                from luggage_planning.motion.motion_frame_contracts import admit_motion_segment, ExecutionContext, TARGET_LINK
                from luggage_description.frame_diagnostics import BoundaryContext
                context = ExecutionContext(BoundaryContext('F15','driver','isolated_pick',request.request_id,
                    request.scene_revision,'world','suction_contact_frame','scene'),TARGET_LINK,'world')
                segment = segment_namespace(admit_motion_segment(record_from_message(request.segment_proposal),context))
                required = 'pick_retreat' if loaded else 'retry_reverse'
                if segment.name!=required or segment.type!='cartesian' or segment.waypoints:
                    raise ValueError('EXACT_PICK_PHASE_PROPOSAL_REQUIRED')
                # Loaded exit must be the measured candidate's existing lift;
                # retry target is recorded by the pickup session, not invented here.
                if loaded and transform_from_pose(segment.target_pose)!=transform_from_pose(segments[-1].target_pose):
                    raise ValueError('PICK_RETREAT_TARGET_MISMATCH')
                segments = [segment]
            captured,baseline,snapshot,scene_query = self._capture(request,deadline)
            joints = baseline.robot_state.joint_state
            names = dict(zip(joints.name,joints.position))
            from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
            start = tuple(float(names[name]) for name in OPERATION_JOINTS)
            stamp = int(joints.header.stamp.sec)*10**9+int(joints.header.stamp.nanosec)
            snapshot = phase_scene(snapshot,geometry=geometry,world_box=world_box,loaded=loaded)
            departure = None
            if loaded:
                # Anchor the departure to actual post-seal TCP, retaining its
                # orientation. Project only within the existing FK tolerance;
                # never shift the fixed tool/box relation after attachment.
                from copy import deepcopy
                import numpy as np
                start_tool = Transform.from_matrix(self.model.urdf.tcp(list(start),self.model.path))
                proposed = transform_from_pose(segments[-1].target_pose)
                outward = -Rotation.from_quat(start_tool.quaternion_xyzw).as_matrix()[:,2]
                distance = float((np.asarray(proposed.translation)-start_tool.translation)@outward)
                finish = Transform(tuple(np.asarray(start_tool.translation)+distance*outward),start_tool.quaternion_xyzw)
                angle = (Rotation.from_quat(proposed.quaternion_xyzw).inv()*Rotation.from_quat(finish.quaternion_xyzw)).magnitude()
                if (distance<=0 or math.dist(finish.translation,proposed.translation)>self.model.position_tolerance_m
                        or angle>self.model.orientation_tolerance_rad):
                    raise ValueError('ACTUAL_DEPARTURE_REFERENCE_MISMATCH')
                segment = deepcopy(segments[-1])
                from luggage_planning.joint_operation.scenes import _pose
                segment.target_pose = _pose(finish)
                segments = [segment]
                departure = (geometry,start_tool,finish,BOX_OBJECT_ID)
            result = self.planner.plan(snapshot,segments,start,request_id=request.request_id,stamp_ns=stamp,
                geometry_digest=geometry.digest(),loaded=loaded,deadline=deadline,
                departure=departure)
            self._finish(request,response,result,captured,baseline,scene_query,stamp,deadline)
        except Exception as error:
            response.success=False;response.motion_segments=[];response.segments=[]
            response.reason_code='ISOLATED_PICK_REFUSED';response.message=str(error)
        finally:
            try:self.record('isolated_build_response',response)
            finally:self.lock.release()
        return response

    def _finish(self,request,response,result,captured,baseline,scene_query,stamp,deadline):
        if not self.map.current(captured.source,deadline=deadline):
            raise ValueError('PICK_PHASE_MAP_CHANGED')
        latest = self.static.admit(self.rpc.call(self.scene_client,scene_query,deadline,'isolated_scene_recheck').scene)
        if proposal_scene_hash(latest)!=proposal_scene_hash(baseline):
            raise ValueError('PICK_PHASE_WORLD_CHANGED')
        from luggage_planning.routing.producer import _leg_record
        from luggage_planning.place.place_service import _route_motion_messages
        records = [_leg_record(leg.name,_trajectory(leg),request.request_id,request.scene_revision,stamp) for leg in result.legs]
        response.motion_segments = _route_motion_messages(records,dict(request_id=request.request_id,scene_revision=request.scene_revision))
        from luggage_mapping.source import map_source_to_message
        response.map_source = map_source_to_message(captured.source)
        response.geometry_digest = result.geometry_digest
        response.certificate_ids = list(result.certificate_ids)
        response.success = True;response.reason_code='ISOLATED_PICK_PHASE_CERTIFIED'

    def _named(self,request,response,deadline):
        from luggage_planning.deploy.named_robot_poses import load_poses_config,named_pose_joints
        from luggage_planning.joint_operation.contracts import JointKnot,OperationLeg,OPERATION_JOINTS
        from luggage_planning.joint_operation.polyline_timing import time_parameterize_joint_polyline
        from luggage_planning.isolated_pick.planner import PickPhasePlan
        captured,baseline,snapshot,query = self._capture(request,deadline)
        if baseline.robot_state.attached_collision_objects:
            raise ValueError('DEBUG_NAMED_POSE_REQUIRES_EMPTY_ARM')
        config = load_poses_config(str(self.node.get_parameter('robot_poses_config').value))
        goal = named_pose_joints(config,request.debug_pose_name)
        joints = baseline.robot_state.joint_state
        values = dict(zip(joints.name,joints.position))
        start = tuple(float(values[name]) for name in OPERATION_JOINTS)
        stamp = int(joints.header.stamp.sec)*10**9+int(joints.header.stamp.nanosec)
        if goal is None:goal=start
        connection = self.planner.connections.connect(snapshot,start,goal,
            request_id=request.request_id+':named',deadline=deadline,cancelled=lambda:False)
        if not connection.complete or not connection.success:
            raise ValueError('NAMED_POSE_CONNECTION:'+connection.reason)
        rows,timing = time_parameterize_joint_polyline(connection.positions,
            self.planner.velocity_scale,self.planner.acceleration_scale)
        leg = OperationLeg('named_pose','pick',request.request_id,request.scene_revision,stamp,
            OPERATION_JOINTS,tuple(JointKnot(tuple(q),tuple(v),tuple(a),(),round(t*1e9))
                for q,v,a,t in zip(rows,timing.velocities_rad,timing.accelerations_rad,timing.times_s)))
        digest = hashlib.sha256(repr((snapshot.identity,leg)).encode()).hexdigest()
        cert = self.planner.certifier.certify(snapshot,leg,digest,deadline=deadline,cancelled=lambda:False)
        if not cert.accepted or not cert.certificate_id:
            raise ValueError('NAMED_POSE_CERTIFICATION:'+cert.reason)
        from luggage_planning.planning_contract.attachment import UNLOADED_ATTACHMENT_DIGEST
        result = PickPhasePlan((leg,),(cert.certificate_id,),UNLOADED_ATTACHMENT_DIGEST)
        self._finish(request,response,result,captured,baseline,query,stamp,deadline)
        return response
