"""Independent plan-only ROS entry; owned observations, read-only native ports."""
import gzip
import hashlib
import json
import math
from pathlib import Path
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from luggage_msgs.msg import SuctionTopDomainV2
from luggage_msgs.srv import CheckPreparedOperationV2, PrepareJointOperationV2

from luggage_description.frame_diagnostics import BoundaryContext
from luggage_description.ros_frame_bindings.poses import pose_from_message
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_perception.ros_suction_domain import domain_from_message, domain_to_message, require_matching_detection
from luggage_perception.suction_acquisition_history import SuctionAcquisitionHistory
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.joint_operation.certification import EndpointModel, NativeOperationCertificationPort
from luggage_planning.joint_operation.collection_diagnostics import diagnostic_roots
from luggage_planning.joint_operation.connection_repair import BoundedConnectionRepair
from luggage_planning.joint_operation.geometric_check import NativeGeometricPathCheck
from luggage_planning.joint_operation.contacts import DirectedContactPort
from luggage_planning.joint_operation.actual_contact import FrozenActualContactPort
from luggage_perception.frozen_suction_service import binding_to_message
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, OperationIdentity, MAX_PLACEMENT_CANDIDATES, DEFAULT_NATIVE_CANDIDATES
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.issuance import IssuedOperationRegistry
from luggage_planning.joint_operation.map_source import map_source_to_message
from luggage_mapping.snapshot import MapSnapshot
from luggage_packing.continuous_support import CONTINUOUS
from luggage_planning.joint_operation.map_inputs import operation_map_port
from luggage_planning.joint_operation.support_parameters import node_support_settings, require_support_elevation
from luggage_planning.joint_operation.endpoints import NativeOperationEndpointPort
from luggage_planning.joint_operation.ik import NativeSnapshotIKPort
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.joint_operation.atlas_activation import require_atlas_disabled, activation_status, STATUS_PARAMETER
from luggage_planning.joint_operation.planner import JointOperationPlanner
from luggage_planning.joint_operation.local_branch_search import LocalBranchSearch
from luggage_planning.joint_operation.preparation import JointOperationPreparation, PreparationInputs
from luggage_planning.joint_operation.preparation_refresh import LatestMapFinalizer, RefreshCapture
from luggage_planning.pick.pickup_collision import pickup_collision_aabb
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from luggage_planning.placement_prior.requests import enumerate_placements, admit_placement_targets
from luggage_planning.placement_prior.snapshot import build_private_snapshot, proposal_scene_hash
from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_planning.joint_operation.preparation_profile import (
    CPP_PREPARE_LIMIT_S, DEFAULT_MAX_PREPARATION_BUDGET_S, PreparationBudget, StageTimings,
    DEFAULT_ACCELERATION_SCALE, DEFAULT_VELOCITY_SCALE, PREPARATION_TERMINAL_EVIDENCE_BYTES,
)
from luggage_planning.place.waypoint_generator import PLACE_RELEASE_GAP_M, DEFAULT_PLACE_CLEARANCE_Z


class JointOperationPrepareNode(Node):
    def __init__(self, **kwargs):
        diagnostic_roots()
        super().__init__('joint_operation_prepare',**kwargs)
        def param(name,default): return self.declare_parameter(name,default).value
        self.map_backend = str(param('map_backend','observer'))
        self.support_settings = node_support_settings(self, self.map_backend)
        from luggage_description.operation_ratios import MIN_SUPPORT_RATIO, checked_ratio
        self.min_support_ratio = checked_ratio('min_support_ratio',
            self.declare_parameter('min_support_ratio', MIN_SUPPORT_RATIO, ParameterDescriptor(read_only=True)).value)
        self.eval_placement_inset_m = float(
            self.declare_parameter('eval_placement_inset_m', 0., ParameterDescriptor(read_only=True)).value)
        if not math.isfinite(self.eval_placement_inset_m) or self.eval_placement_inset_m < 0.:
            raise ValueError('INVALID_EVAL_PLACEMENT_INSET')
        ratios_digest = self.declare_parameter(
            'operation_ratios_sha256', '', ParameterDescriptor(read_only=True)).value
        require_atlas_disabled(param('atlas_mode', 'disabled'))
        if any(param(name, '') for name in
               ('atlas_npz', 'atlas_yaml', 'atlas_qualification_file', 'atlas_scene_tf_config')):
            raise ValueError('OPERATION_ATLAS_RETIRED')
        self.budget = PreparationBudget(float(param('max_preparation_budget_s',
                                                   DEFAULT_MAX_PREPARATION_BUDGET_S)))
        self.refresh_attempts = param('preparation_refresh_attempts',2)
        if type(self.refresh_attempts) is not int or not 1 <= self.refresh_attempts <= 8:
            raise ValueError('BOUNDED_REFRESH_ATTEMPTS_REQUIRED')
        self.revision = param('frame_scene_revision','')
        xml,semantic = param('robot_description',''),param('robot_description_semantic','')
        if not self.revision or not xml or not semantic:
            raise ValueError('explicit scene revision, world-rooted model and SRDF required')
        self.container = Transform(param('container_translation',[float('nan')]*3),
                                   param('container_quaternion_xyzw',[float('nan')]*4))
        self.model = EndpointModel(xml,semantic,position_tolerance_m=param('endpoint_position_tolerance_m',.002),
                                  orientation_tolerance_rad=param('endpoint_orientation_tolerance_rad',.02))
        self.postprocess_backend = str(param('trajectory_postprocess_backend','off'))
        if self.postprocess_backend not in ('off','ompl_totg','drake','trajopt'):
            raise ValueError('UNKNOWN_POSTPROCESS_BACKEND')
        self.postprocess_model = (xml,semantic)
        scene_path = param('scene_tf_config','')
        if not scene_path:
            raise ValueError('EXPLICIT_APERTURE_SCENE_CONFIG_REQUIRED')
        scene_config = load_scene_tf_config(scene_path)
        self.static_world = StaticWorldAdmission(scene_config,self.container,
            mesh_path=param('container_collision_mesh',''))
        aperture = ApertureGeometry.from_scene(scene_config)
        contact_path = param('suction_contact_model_config','')
        if not contact_path:
            from ament_index_python.packages import get_package_share_directory
            contact_path = str(Path(get_package_share_directory('luggage_description'))/'config/suction_contact_model.yaml')
        contact_model = load_suction_contact_model(contact_path)
        self.limits = load_attachment_geometry_policy(param('attachment_geometry_config',''))
        self.margin = float(param('collision_margin_m',0.))
        self.vertical_margin = float(param('vertical_collision_margin_m',self.margin))
        self.start_tolerance = float(param('start_tolerance_rad',.01))
        self.slot_limit = int(param('geometric_slot_limit',256))
        if (not math.isfinite(self.margin) or self.margin < 0
                or not math.isfinite(self.vertical_margin) or self.vertical_margin < 0
                or not math.isfinite(self.start_tolerance)
                or self.start_tolerance < 0 or not 1 <= self.slot_limit <= 2048):
            raise ValueError('finite nonnegative margins and bounded geometry pool required')
        self.pickup_id = str(param('pickup_object_id',BOX_OBJECT_ID))
        self.domain,self.joints = None,None
        self.domain_history = SuctionAcquisitionHistory(
            max_records=param('observed_domain_record_limit',16),
            max_bytes=param('observed_domain_byte_limit',16*1024*1024),
            lifetime_s=param('observed_domain_lifetime_s',60.))
        self._active,self._state_lock = threading.Lock(),threading.Lock()
        self.issued = IssuedOperationRegistry(
            max_plans=param('issued_plan_limit',16),
            max_bytes=param('issued_plan_byte_limit',16*1024*1024),
            lifetime_s=param('issued_plan_lifetime_s',300.))
        self._inflight = {}
        self._rpc_completions = {}
        self._evidence = str(param('evidence_dir',''))
        self._evidence_seq,self._evidence_bytes = 0,0
        self._request_evidence_bytes=0
        self._evidence_lock = threading.Lock()
        if self._evidence: Path(self._evidence).mkdir(parents=True,exist_ok=False)
        def recorder(port): return lambda kind,value:self._record(port+'_'+kind,value)
        contacts = DirectedContactPort(self,recorder=recorder('quality'))
        self.observed_contacts = FrozenActualContactPort(self,recorder=recorder('observation'))
        endpoints = NativeOperationEndpointPort(self,recorder=recorder('local'))
        from luggage_planning.joint_operation.connection_configuration import ConnectionConfiguration
        connection_configuration = ConnectionConfiguration(**{name:param('connection_'+name,default)
            for name,default in dict(backend='legacy',interface='v2',random_seed=0,
                direct_check=True,reuse_graph=False,routing='ordered').items()})
        result_bytes,native_bytes = connection_configuration.partition_bytes(
            param('search_session_max_bytes',1024*1024*1024))
        connections,self.connection_sessions = connection_configuration.create_port(self,
            recorder=recorder,max_edge_s=float(param('connection_max_edge_s',2.)),native_bytes=native_bytes)
        repair_enabled = param('connection_guide_repair_enabled',True)
        max_repairs = param('connection_max_repairs',2)
        self._record('connection_configuration',json.dumps(dict(
            **connection_configuration.prepare_parameters,result_cache_bytes=result_bytes,
            native_cache_bytes=native_bytes,connection_guide_repair_enabled=repair_enabled,
            connection_max_repairs=max_repairs),sort_keys=True).encode())
        if (type(repair_enabled) is not bool or type(max_repairs) is not int
                or not 1 <= max_repairs <= 8):
            raise ValueError('BOUNDED_CONNECTION_REPAIR_CONFIGURATION_REQUIRED')
        connection_repair = None
        if repair_enabled:
            connection_repair = BoundedConnectionRepair(connections,
                NativeGeometricPathCheck(self,recorder=recorder('connection_check'),
                    max_query_s=connections.max_edge_s),max_repairs=max_repairs)
        aperture_router = connection_configuration.create_router(aperture,self.model,
            NativeSnapshotIKPort(self,self.model,recorder=recorder('aperture_ik')),connections,
            hull=descriptor_from_scene_config(scene_config),
            max_points=param('aperture_max_points_per_heading',6),
            max_seeds=param('aperture_max_ik_seeds',3),connection_repair=connection_repair)
        velocity = float(param('velocity_scale', DEFAULT_VELOCITY_SCALE))
        acceleration = float(param('acceleration_scale', DEFAULT_ACCELERATION_SCALE))
        self._postprocess_record = recorder('postprocess')
        vmax,amax = cartesian_joint_limits(velocity, acceleration,
            use_sim_time=self.get_parameter('use_sim_time').value)
        certifier = NativeOperationCertificationPort(self,self.model,velocity_limits=(vmax,)*6,
            acceleration_limits=(amax,)*6,release_drop_m=PLACE_RELEASE_GAP_M,recorder=recorder('certification'),
            aperture_router=aperture_router)
        from luggage_planning.joint_operation.path_cache import SuccessfulPathCache
        cache_directory = str(param('successful_path_cache_directory',
            str(Path.home()/'.ros'/'luggage_successful_paths')))
        path_cache = SuccessfulPathCache(cache_directory) if cache_directory else None
        from luggage_planning.joint_operation.search_configuration import SearchConfiguration, create_search
        from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
        from .ranker_selection import resolve_prepare_selection
        search_mode = str(param('search_mode', 'legacy'))
        geometry_hash = descriptor_from_scene_config(scene_config).geometry_hash
        selection = resolve_prepare_selection(param, search_mode, geometry_hash)
        ranker_identity = () if selection.position_ranker == 'native' else (
            selection.position_ranker, selection.weights_sha256, selection.manifest_sha256)
        search_configuration = SearchConfiguration(
            mode=search_mode, ranker_identity=ranker_identity,
            allowed_orientation_ids=tuple(param('search_allowed_orientations',['wdh','dwh'])),
            session_max_bytes=result_bytes, pipeline_mode=str(param('pipeline_mode','reference')),
            placement_policy=str(param('placement_policy','legacy')),
            identity_reuse=param('search_identity_reuse',False),
            candidate_expansion=str(param('candidate_expansion','reference')),
            contact_quality_reuse=param('contact_quality_reuse',False),
            prune_certified_layout_ties=param('prune_certified_layout_ties',False),
            candidate_group_capacity=param('candidate_group_capacity',4096),
            contact_quality_cache_capacity=param('contact_quality_cache_capacity',4096))
        planner, search_policy = create_search(search_configuration,endpoints,connections,certifier,
            phase_factory=lambda:NativeOperationPhasePort(self,recorder=recorder('local_phase')),
            velocity_scale=velocity,
            acceleration_scale=acceleration,certification_reserve_s=float(param('certification_reserve_s',5.)),
            max_candidates=param('max_native_candidates',DEFAULT_NATIVE_CANDIDATES),
            max_branch_attempts=param('max_branch_attempts',3),
            max_branch_attempts_per_candidate=param('max_branch_attempts_per_candidate',2),
            aperture_router=aperture_router,path_cache=path_cache,
            branch_search=LocalBranchSearch(self.model))
        status = activation_status('disabled', None, aperture_router, None,
            model_sha256=self.model.model_sha256, reason='ATLAS_DISABLED')
        self.declare_parameter(STATUS_PARAMETER,json.dumps(status,sort_keys=True),
            ParameterDescriptor(read_only=True,description='Actual post-wiring atlas activation; not motion approval.'))
        self._record('atlas_activation',json.dumps(status,sort_keys=True).encode())
        self._record('search_configuration',json.dumps(dict(mode=search_configuration.mode,
            allowed_orientations=[value.value for value in search_configuration.allowed_orientation_ids],
            session_max_bytes=search_configuration.session_max_bytes,
            identity=search_configuration.identity),sort_keys=True).encode())
        self.preparation = JointOperationPreparation(contacts,planner,contact_model,self.limits,
            search_policy=search_policy,
            max_center_checks=int(param('max_center_checks',256)),
            placement_batch_size=param('placement_batch_size',4),
            max_contact_proposals_per_direction=param('max_contact_proposals_per_direction',2),atlas=None,
            atlas_unavailable_reason='ATLAS_DISABLED',budget=self.budget)
        from .vertical_selection import node_policy
        self.vertical_policy = node_policy(param, self.margin, self.vertical_margin)
        canonical_geometry = param('canonical_phase_geometry', search_configuration.mode == 'canonical')
        if canonical_geometry != (search_configuration.mode == 'canonical'):
            raise ValueError('SEARCH_AND_GEOMETRY_MODE_MISMATCH')
        self.map_port = operation_map_port(self, backend=self.map_backend,
            scene_config=scene_config, param=param, call=self._call, recorder=self._record,
            canonical_geometry=canonical_geometry,pipeline_mode=search_configuration.pipeline_mode)
        require_support_elevation(self.support_settings, self.map_port)
        self.cpp_decision = None
        if param('simulation_cpp_decision', False):
            if (not self.get_parameter('use_sim_time').value or not self._evidence
                    or search_mode != 'canonical' or ranker_identity or self.postprocess_backend != 'off'
                    or self.vertical_policy is None):
                raise ValueError('CPP_SIMULATION_PROFILE_REQUIRED')
            from luggage_decision_tools.live import MeasuredDecision
            self.cpp_decision = MeasuredDecision(Path(self._evidence)/'cpp', scene_config, xml, semantic,
                                                 self.preparation, policy=self.vertical_policy,
                                                 support_policy=self.support_settings['support_policy'],
                                                 support_thresholds=self.support_settings.get('support_thresholds'),
                                                 min_support_ratio=self.min_support_ratio,
                                                 ratios_digest=ratios_digest,
                                                 eval_placement_inset_m=self.eval_placement_inset_m)
            self.context.on_shutdown(self.cpp_decision.close)
        elif self.support_settings['support_policy'] == CONTINUOUS:
            raise ValueError('CONTINUOUS_SUPPORT_REQUIRES_CPP_DECISION')
        elif self.vertical_policy is not None:
            raise ValueError('VERTICAL_POLICY_REQUIRES_SIMULATION_CPP')
        self.scene_client = self.create_client(GetPlanningScene,'/get_planning_scene')
        from luggage_planning.joint_operation.view_owner import PickupViewPrepareOwner
        self.pickup_views=PickupViewPrepareOwner(self,param=param,connections=connections,
            velocity_scale=velocity,acceleration_scale=acceleration,
            velocity_limits=certifier.velocity_limits,acceleration_limits=certifier.acceleration_limits,
            max_samples=certifier.max_samples)
        from luggage_planning.joint_operation.view_reprepare import PickupViewReprepareOwner
        self.pickup_view_reprepare = PickupViewReprepareOwner(self.pickup_views)
        # Detector publishes a sensor stream. A RELIABLE reader cannot receive
        # a BEST_EFFORT writer; frozen quality RPCs provide retained evidence.
        sensor_qos = QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(SuctionTopDomainV2,'/luggage/suction_top_domain_v2',self._domain,sensor_qos)
        self.create_subscription(JointState,'/joint_states',self._joints,10)
        self._position_ranker = None
        if ranker_identity:
            from .ranker_client import RankerClient
            def record_decision(decision):
                self._record('position_ranking', json.dumps(decision, sort_keys=True).encode())

            ranker = RankerClient(selection, geometry_hash, recorder=record_decision)
            self._position_ranker = ranker
            self.context.on_shutdown(ranker.close)
            self.preparation.position_ranker = ranker
            receipt = json.dumps(dict(mode=selection.position_ranker, receipt=ranker.receipt,
                                      configuration=search_configuration.identity), sort_keys=True)
            self._record('ranker_ready', receipt.encode())
            self.get_logger().info('ranker_ready ' + receipt)
        self.create_service(PrepareJointOperationV2,'/joint_operation/prepare',self._prepare,
                            callback_group=ReentrantCallbackGroup())
        self.create_service(CheckPreparedOperationV2,'/joint_operation/check_prepared',self._check_prepared,
                            callback_group=ReentrantCallbackGroup())

        if self.vertical_policy is not None:
            from luggage_msgs.srv import CheckPreparedOperationV3
            self.create_service(CheckPreparedOperationV3, '/joint_operation/check_prepared_v3',
                                self._check_prepared, callback_group=ReentrantCallbackGroup())

    def _check_prepared(self,request,response):
        from luggage_msgs.msg import FrozenSuctionObservationV2
        response.current = False
        response.frozen_observation = FrozenSuctionObservationV2()
        response.map_source = map_source_to_message(None)
        response.reason = 'PLAN_NOT_CURRENTLY_ISSUED'
        try:
            issued = self.issued.lookup(request.plan.plan_digest)
            if issued is not None:
                # Expectations come from the owner, not the client's fields.
                plan = operation_plan_from_message(request.plan,issued.identity,issued.plan_digest)
                selected = self.issued.vertical_selection(plan)
                if selected is not None:
                    if selected.policy_digest != getattr(request, 'policy_digest', None):
                        response.reason = 'VERTICAL_POLICY_MISMATCH'
                        return response
                    from dataclasses import asdict
                    for key, value in asdict(selected).items():
                        setattr(response, key, value)
                elif hasattr(request, 'policy_digest'):
                    response.reason = 'VERTICAL_SELECTION_REQUIRED'
                    return response
                response.current = self.issued.current(plan)
                binding = self.issued.contact_binding(plan) if response.current else None
                if binding is not None:response.frozen_observation = binding_to_message(binding)
                if response.current:response.map_source = map_source_to_message(self.issued.map_source(plan))
                response.reason = 'OWNER_ISSUANCE_CURRENT' if response.current else 'PLAN_NOT_CURRENTLY_ISSUED'
        except Exception as error:
            response.current = False
            response.reason = 'ISSUANCE_CHECK_REFUSED:'+type(error).__name__
        return response

    def destroy_node(self):
        if getattr(self, 'cpp_decision', None) is not None:
            self.cpp_decision.close()
        ranker = getattr(self, '_position_ranker', None)
        if ranker is not None:
            ranker.close()
        return super().destroy_node()

    def _record(self,boundary,value):
        if not self._evidence: return
        with self._evidence_lock:
            self._record_owned(boundary,value)

    def _begin_request_evidence(self):
        # Only the admitted single preparation owner resets this allowance.
        if self._evidence:
            with self._evidence_lock:self._request_evidence_bytes=0

    def _record_owned(self,boundary,value):
        raw = value if isinstance(value,bytes) else serialize_message(value)
        # Full private scenes repeat at native boundaries. Lossless compression
        # keeps those exact replay inputs without spending the budget on copies
        # of the same mesh. Budget counts bytes actually retained on disk.
        stored = gzip.compress(raw,compresslevel=1,mtime=0)
        limit = self.budget.evidence_byte_limit
        if boundary in ('prepare_response', 'issuance_failure_response'):
            limit += PREPARATION_TERMINAL_EVIDENCE_BYTES
        if self._request_evidence_bytes+len(stored) > limit:
            raise RuntimeError('OPERATION_EVIDENCE_BUDGET_EXHAUSTED')
        self._evidence_seq += 1;self._evidence_bytes += len(stored)
        self._request_evidence_bytes+=len(stored)
        name = '%05d.cdr.gz'%self._evidence_seq
        (Path(self._evidence)/name).write_bytes(stored)
        with (Path(self._evidence)/'boundaries.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(file=name,boundary=boundary,bytes=len(raw),
                encoding='gzip',stored_bytes=len(stored),
                stored_sha256=hashlib.sha256(stored).hexdigest(),
                monotonic_ns=time.monotonic_ns(),sha256=hashlib.sha256(raw).hexdigest()))+'\n')

    def _domain(self,message):
        from luggage_perception.ros_suction_domain import acquisition_metadata_from_message
        error = None
        try: domain = domain_from_message(message)
        except (TypeError,ValueError) as failure:
            domain, error = None, str(failure)
        with self._state_lock:
            if domain is None:
                before = self.domain_history.diagnostics()
                if message.valid:
                    self.domain_history.clear('MALFORMED_CLAIMED_VALID_DOMAIN:'+str(error))
                else:
                    self.domain_history.unavailable(**acquisition_metadata_from_message(message),
                        reason=message.reason)
                # One immutable slot, exported at the next request boundary.
                # Preserve the exact rejection without an unbounded frame log.
                self._last_domain_rejection = (serialize_message(message), dict(
                    decoder_error=error, before=before, after=self.domain_history.diagnostics()))
            else:
                self.domain_history.remember(domain)
            self.domain = domain

    def _joints(self,message):
        try:
            if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
                raise ValueError('ambiguous joint state')
            values = dict(zip(message.name,message.position))
            q = tuple(float(values[name]) for name in OPERATION_JOINTS)
            if not all(math.isfinite(v) for v in q): raise ValueError('finite joints required')
            stamp = int(message.header.stamp.sec)*10**9+int(message.header.stamp.nanosec)
            current = (stamp,q)
        except (TypeError,ValueError,KeyError): current = None
        with self._state_lock: self.joints = current

    def _current(self,request,*,frozen_domain=None):
        with self._state_lock:
            joints = self.joints
            rejection = getattr(self, '_last_domain_rejection', None)
            if frozen_domain is not None:
                domain = frozen_domain
            else:
                detection = request.detection
                stamp = detection.header.stamp
                domain = self.domain_history.domain_for_acquisition((detection.id,
                    int(request.generation),int(stamp.sec)*10**9+int(stamp.nanosec),
                    detection.header.frame_id,self.preparation.model.identity_hash))
        if rejection is not None:
            self._record('latest_rejected_domain_input',rejection[0])
            self._record('latest_rejected_domain_transition',json.dumps(rejection[1]).encode())
        if domain is None or joints is None:
            stamp=request.detection.header.stamp
            missing_inputs = [name for name,available in (
                ('observed_domain',domain is not None),('joint_state',joints is not None))
                if not available]
            # This is input availability, not evidence that another camera view
            # would help. Keep all absent inputs when both are unavailable.
            reason = ('OBSERVATION_AND_JOINTS_UNAVAILABLE' if len(missing_inputs)==2
                else 'OBSERVED_DOMAIN_UNAVAILABLE' if domain is None
                else 'CURRENT_JOINT_STATE_UNAVAILABLE')
            self._record('domain_handoff_unavailable',json.dumps(dict(
                reason=reason,missing_inputs=missing_inputs,
                requested_box_id=request.detection.id,requested_generation=int(request.generation),
                requested_stamp_ns=int(stamp.sec)*10**9+int(stamp.nanosec),
                domain_available=domain is not None,joints_available=joints is not None,
                history=self.domain_history.diagnostics())).encode())
            raise ValueError(reason)
        if frozen_domain is None:
            self._record('domain_admission_input',domain_to_message(domain))
            from luggage_planning.planning_contract.attachment import ATTACHMENT_MAX_AGE_NS
            if not 0 <= self.get_clock().now().nanoseconds-domain.stamp_ns <= ATTACHMENT_MAX_AGE_NS:
                raise ValueError('INITIAL_STATIONARY_OBSERVATION_AGE_REFUSED')
        require_matching_detection(domain,request.detection,generation=int(request.generation),
                                   contact_model_hash=self.preparation.model.identity_hash)
        if (not request.robot_state_stamp_valid or joints[0] < request.robot_state_stamp_ns
                or len(request.start_joints) != len(OPERATION_JOINTS)
                or any(not math.isfinite(b) or abs(a-b)>self.start_tolerance
                       for a,b in zip(joints[1],request.start_joints))):
            raise ValueError('CURRENT_START_STATE_MISMATCH')
        return domain

    def _call(self,client,request,deadline,boundary,*,late_response=None):
        if time.monotonic() >= deadline: raise TimeoutError('OPERATION_DEADLINE')
        old = self._inflight.get(client)
        completion = self._rpc_completions.get(client)
        if ((old is not None and not old.done()) or
                (completion is not None and not completion.is_set())):
            raise RuntimeError(boundary+'_BACKEND_BUSY')
        if not client.service_is_ready(): raise RuntimeError(boundary+'_BACKEND_UNAVAILABLE')
        self._record(boundary+'_request',request)
        event = threading.Event()
        future = self._inflight[client] = client.call_async(request)
        consumed = self._rpc_completions[client] = threading.Event()
        guard = threading.Lock()
        state = dict(abandoned=False,cleaned=False)
        def clean_late():
            with guard:
                if not state['abandoned'] or state['cleaned'] or not future.done():return
                state['cleaned'] = True
            try:
                result = future.result()
                if late_response is not None and result is not None:
                    try:self._record(boundary+'_late_response',result)
                    finally:late_response(result)
            except Exception as error:self.get_logger().error('LATE_RESPONSE_CLEANUP_FAILED:'+str(error))
            finally:consumed.set()
        def complete(_):
            event.set()
            clean_late()
        future.add_done_callback(complete)
        returned = False
        try:
            while not event.wait(min(.01,max(0.,deadline-time.monotonic()))):
                if time.monotonic() >= deadline: raise TimeoutError('OPERATION_DEADLINE')
            result = future.result()
            self._record(boundary+'_response',result)
            if time.monotonic() >= deadline: raise TimeoutError('OPERATION_DEADLINE')
            returned = True
            return result
        finally:
            if not returned:
                with guard:state['abandoned'] = True
                clean_late()
            else:consumed.set()

    def _capture_map(self,request,deadline,*,latest=False):
        captured = self.map_port.capture(scene_revision=self.revision,request_id=request.request_id,
            expected_epoch=request.expected_map_epoch,
            expected_revision=None if latest else request.expected_map_revision,
            deadline=deadline,require_latest=False)
        return captured.surface,captured.volume,captured.source

    def _scene(self,deadline):
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.SCENE_SETTINGS|PlanningSceneComponents.ROBOT_STATE|
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS|PlanningSceneComponents.WORLD_OBJECT_NAMES|
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY|PlanningSceneComponents.OCTOMAP|PlanningSceneComponents.TRANSFORMS|
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX|PlanningSceneComponents.LINK_PADDING_AND_SCALING)
        return self.static_world.admit(self._call(self.scene_client,request,deadline,'scene').scene)

    def _placements(self,request,confirmed,volume,*,ranking_geometry=None,ranking_snapshot=None):
        from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
        dimensions=(request.detection.width,request.detection.depth,request.detection.height)
        mode=getattr(request,'placement_task_mode','')
        if mode not in ('','floor','stack') or (mode and request.slots):
            raise ValueError('AMBIGUOUS_OR_UNKNOWN_PLACEMENT_TASK')
        if mode:
            from luggage_planning.placement_prior.task_slots import observed_placement_slots
            slots,report=observed_placement_slots(confirmed,volume,dimensions,mode,
                limits=self.limits,margin=self.margin,vertical_margin=self.vertical_margin,proposal_pool=True)
            self._record('placement_task_candidates.json',json.dumps(report,sort_keys=True).encode())
            if not slots:raise ValueError('NO_OBSERVED_'+mode.upper()+'_PLACEMENT')
            return tuple(PlacementCandidate('observed-'+str(index),slot) for index,slot in enumerate(slots))
        if request.slots:
            result = []
            for index,slot in enumerate(request.slots):
                context = BoundaryContext('JOINT_SLOT','caller','joint_operation',slot.identity.request_id,
                    self.revision,'container_link','box_center','scene')
                record = pose_from_message(slot,'slot',context)
                target = Transform(record['position'],record['quaternion_xyzw'])
                result.append(PlacementCandidate('requested-'+str(index),target))
            admitted = admit_placement_targets(confirmed,dimensions,
                tuple(candidate.container_from_box for candidate in result),volume=volume)
            if not all(admitted):
                raise ValueError('REQUESTED_SLOT_NOT_GEOMETRICALLY_ADMITTED')
            return tuple(result)
        # A centred contact is a cheap ranking proposal. Actual directed
        # contact/attachment and native checks remain the motion authority.
        if ranking_geometry is None:
            ranking_geometry=freeze_geometry(dimensions,(0.,0.,dimensions[2]/2),(1.,0.,0.,0.),self.limits)
        scene_bounds=()
        if ranking_snapshot is not None:
            from luggage_planning.placement_prior.clearance_geometry import scene_box_bounds
            scene_bounds=scene_box_bounds(ranking_snapshot,pickup_object_id=self.pickup_id)
        pool = enumerate_placements(confirmed,dimensions,min(self.slot_limit,request.candidate_limit),volume=volume,margin=self.margin,
            ranking_geometry=ranking_geometry,release_gap_m=PLACE_RELEASE_GAP_M,
            vertical_margin=self.vertical_margin,approach_clearance_m=DEFAULT_PLACE_CLEARANCE_Z,
            scene_bounds=scene_bounds,proposal_pool=True)
        # Diversity selects membership; execution retains floor/depth priority.
        # The preparation cursor continues batches under the same request caps.
        return pool

    def _prepare(self,request,response,*,latest_map=False):
        from luggage_msgs.msg import JointOperationPlanV2
        started = time.monotonic();response.success = False;response.plan = JointOperationPlanV2()
        response.unresolved_contacts = []
        issued_plan = None
        selected_vertical = None
        domain = None
        observed = None
        map_source = None
        bound_admission = None
        response.trace_json,response.elapsed_s = '[]',0.
        if not self._active.acquire(blocking=False):
            response.reason = 'OPERATION_PREPARATION_BUSY';return response
        self._begin_request_evidence()
        self.pickup_views.contexts.forget(request.request_id)
        budget_value = request.budget_s if math.isfinite(request.budget_s) else str(request.budget_s)
        root_trace = [('preparation_budget',budget_value,self.budget.max_budget_s,
                       'diagnostic_watchdog_not_latency_target'),
                      ('preparation_evidence_budget',self.budget.evidence_byte_limit,
                       PREPARATION_TERMINAL_EVIDENCE_BYTES,'stored_bytes_per_request')]
        timing = StageTimings('root',root_trace,unit=request.request_id)
        def admit_request():
            if (not self.budget.admits(request.budget_s)
                    or not request.request_id or not request.observation_id or not 1 <= request.candidate_limit <= MAX_PLACEMENT_CANDIDATES
                    or len(request.slots)>32
                    or request.expected_model_sha256 != self.model.model_sha256):
                raise ValueError('PREPARATION_INPUT_IDENTITY_MISMATCH')
            pickup_collision_aabb(request.detection)
        def sync_trace():
            # Keep the core trace separate so repeated synchronization after
            # issuance does not duplicate root stages in the returned response.
            response.trace_json = json.dumps(core_trace+root_trace,separators=(',',':'),allow_nan=False)
            response.elapsed_s = time.monotonic()-started
        core_trace = []
        try:
            self._record('prepare_request',request)
            timing.call('input_admission',admit_request)
            deadline = started+request.budget_s
            if self.cpp_decision is not None:
                deadline = min(deadline, started + CPP_PREPARE_LIMIT_S)
            self.connection_sessions.begin(request.request_id,deadline)
            domain = timing.call('domain_admission',self._current,request)
            retained = timing.call('frozen_observation',self.observed_contacts.retain,domain,request.detection,
                request_id=request.request_id,observation_id=request.observation_id,
                deadline=deadline,cancelled=lambda:False)
            if not retained.retained:raise ValueError(retained.reason)
            observed = retained.observation
            if latest_map:
                # Private recovery handoff: capture latest map once, within the
                # original epoch/config, after fresh domain admission.
                confirmed,volume,map_source = timing.call('map_capture',self._capture_map,
                    request,deadline,latest=True)
                if map_source is None:raise ValueError('CONTINUATION_REQUIRES_MAP_SOURCE')
                request.expected_map_revision = map_source.map_revision
                self._record('continuation_map_bound_request',request)
            else:
                confirmed,volume,map_source = timing.call('map_capture',self._capture_map,request,deadline)
            record = confirmed.record()
            if (record['geometry_hash'],record['map_revision'],record['scene_revision']) != (
                    request.geometry_hash,request.expected_map_revision,self.revision):
                raise ValueError('OCC_INPUT_IDENTITY_MISMATCH')
            baseline = timing.call('base_scene',self._scene,deadline)
            expected_world = proposal_scene_hash(baseline)
            snapshot = timing.call('private_scene',build_private_snapshot,
                confirmed,baseline,self.model.model_sha256,self.container,
                                              collision_margin_m=self.margin,volume=volume,
                                              vertical_collision_margin_m=self.vertical_margin)
            if self.cpp_decision is not None:
                if request.slots or request.placement_task_mode:
                    raise ValueError('CPP_EXPLICIT_PLACEMENT_TASK_UNSUPPORTED')
                placements = ()
            else:
                from luggage_planning.joint_operation.candidates import centered_ranking_geometry
                ranking_geometry = centered_ranking_geometry(domain,self.limits)
                placements = timing.call('placement_candidates',self._placements,request,confirmed,volume,
                                         ranking_geometry=ranking_geometry,ranking_snapshot=snapshot)
            reference = Transform.from_matrix(self.model.urdf.tcp(list(request.start_joints),self.model.path))
            from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
            bound_admission=BoundPlacementAdmission(confirmed,volume,self.container,
                min_support_ratio=self.min_support_ratio,
                release_gap_m=PLACE_RELEASE_GAP_M,
                obstacle_margin_xyz=(self.margin,self.margin,self.vertical_margin),
                replay_store=(Path(self._evidence)/'admission'/hashlib.sha256(
                    request.request_id.encode()).hexdigest() if self._evidence else None),
                request_id=request.request_id, observation_id=request.observation_id)
            from luggage_planning.joint_operation.hull_boundary_voxels import HullBoundaryVoxels
            from luggage_description.container_geometry import normalize_descriptor
            boundary_voxels = timing.call('hull_boundary_voxels', HullBoundaryVoxels,
                normalize_descriptor(json.loads(confirmed.confirmation_json)['geometry_descriptor']),
                bound_admission.volume.origin, bound_admission.volume.resolution,
                bound_admission.volume.dimensions)
            inputs = PreparationInputs(snapshot,domain,placements,reference,self.pickup_id,
                                       observed,bound_admission,boundary_voxels)
            captured_maps = {map_source:MapSnapshot(map_source,confirmed,volume)}
            def observation_current(limit):
                checked = self.observed_contacts.retain(domain,request.detection,
                    request_id=request.request_id,observation_id=request.observation_id,
                    expected_observation=observed,deadline=limit,cancelled=lambda:False)
                return (checked.retained and checked.observation.binding==observed.binding
                    and self._current(request,frozen_domain=domain).digest()==domain.digest())
            def revalidate(current,limit):
                # Check again after the asynchronous scene read: subscriptions
                # can advance the map/domain/joints while that read is pending.
                scene = self._scene(limit)
                observed_current = observation_current(limit)
                map_current = self.map_port.planning_current(captured_maps[map_source],deadline=limit)
                return (map_current
                    and observed_current
                    and proposal_scene_hash(scene)==expected_world)
            def capture_latest(limit):
                surface,latest_volume,source = self._capture_map(request,limit,latest=True)
                captured_maps[source]=MapSnapshot(source,surface,latest_volume)
                scene = self._scene(limit)
                fresh_snapshot = build_private_snapshot(surface,scene,self.model.model_sha256,self.container,
                    collision_margin_m=self.margin,volume=latest_volume,
                    vertical_collision_margin_m=self.vertical_margin)
                return RefreshCapture(surface,latest_volume,source,scene,fresh_snapshot)
            finalizer = LatestMapFinalizer(original_surface=confirmed,original_source=map_source,
                original_snapshot=snapshot,baseline_hash=expected_world,capture=capture_latest,
                read_baseline=self._scene,source_current=lambda source,limit:
                    self.map_port.planning_current(captured_maps[source],deadline=limit),observation_current=observation_current,
                certification=self.preparation.planner.certification,attempts=self.refresh_attempts)
            def finalize(plan,candidate,current,limit):
                nonlocal map_source
                result = finalizer.finalize(plan,candidate,current,limit)
                if result.plan is not None:map_source = result.map_source
                return result
            kwargs = dict(deadline=deadline,revalidate=revalidate)
            kwargs['finalize'] = finalize
            if self.postprocess_backend != 'off':
                import tempfile
                from ament_index_python.packages import get_package_prefix
                from luggage_planning.trajectory_postprocess.native_worker import NativePostprocessWorker
                from luggage_planning.trajectory_postprocess.operation import CarryPostprocessor
                worker = NativePostprocessWorker(
                    get_package_prefix('luggage_planning')+'/lib/luggage_planning/trajectory_postprocess_worker',
                    scratch_directory=tempfile.gettempdir(), recorder=self._postprocess_record,
                    backend=self.postprocess_backend)
                optimizer = CarryPostprocessor(worker,*self.postprocess_model,self.preparation.planner.certification)
                kwargs['postprocess'] = lambda plan,candidate,spans,limit,trace:optimizer.improve(
                    plan,candidate,spans,deadline=limit,cancelled=lambda:False,
                    current=lambda end:revalidate(inputs,end),trace=trace)

            if self.cpp_decision is None:
                timing.call('whole_preparation',self.preparation.prepare,request,response,inputs,**kwargs)
            else:
                selected_vertical = timing.call('measured_cpp', self.cpp_decision.prepare,
                    request, response, inputs, captured_maps[map_source], started, deadline, finalize, root_trace)
                if response.success and self.vertical_policy is not None and selected_vertical is None:
                    raise ValueError('MISSING_VERTICAL_SELECTION')
            if response.success:
                # Internal owner output, before publication; external check
                # requests instead decode against the retained owner identity.
                identity = OperationIdentity(**{name:getattr(response.plan,name)
                    for name in OperationIdentity.__dataclass_fields__})
                issued_plan = operation_plan_from_message(response.plan,identity,response.plan.plan_digest)
        except Exception as error:
            response.success = False;response.plan = JointOperationPlanV2()
            response.unresolved_contacts = []
            response.reason = 'PREPARATION_REFUSED:'+type(error).__name__+':'+str(error)
        finally:
            try:
                self.connection_sessions.finish()
            except Exception as error:
                response.success=False;response.plan=JointOperationPlanV2()
                response.reason='PREPARATION_CONNECTION_CLEANUP_FAILED:'+type(error).__name__+':'+str(error)
            if (not response.success and response.reason == 'SEARCH_INCOMPLETE'
                    and bound_admission is not None and bound_admission.observation_needs):
                root_trace.append(('container_observation_needs', bound_admission.observation_needs))
            core_trace = json.loads(response.trace_json)
            outstanding = [dict(service=getattr(client, 'srv_name', type(client).__name__),
                future_done=future.done(), cleanup_complete=(
                    self._rpc_completions.get(client) is None or self._rpc_completions[client].is_set()))
                for client, future in getattr(self, '_inflight', {}).items()
                if not future.done() or (self._rpc_completions.get(client) is not None
                                        and not self._rpc_completions[client].is_set())]
            root_trace.append(('outstanding_rpc_at_response', outstanding))
            sync_trace()
            try: self._record('prepare_response',response)
            except Exception as error:
                # Capture failure cannot leave a certified response active or
                # strand the ROS request by escaping from the service callback.
                response.success = False;response.plan = JointOperationPlanV2()
                response.reason = 'PREPARATION_EVIDENCE_FAILED:'+type(error).__name__
                if str(error) == 'OPERATION_EVIDENCE_BUDGET_EXHAUSTED':
                    response.reason += ':'+str(error)
                response.unresolved_contacts = []
                self.get_logger().error(response.reason+':'+str(error))
            else:
                self.pickup_views.remember(request,response,domain,observed)
                if response.success:
                    try:
                        timing.call('plan_issuance',self.issued.issue,issued_plan,
                                    contact_binding=observed.binding,map_source=map_source,
                                    vertical=selected_vertical,
                                    deadline=deadline if self.cpp_decision is not None else None)
                    except Exception as error:
                        response.success = False;response.plan = JointOperationPlanV2()
                        response.reason = 'PREPARATION_ISSUANCE_FAILED:'+type(error).__name__
                        self.get_logger().error(response.reason+':'+str(error))
                        sync_trace()
                        try: self._record('issuance_failure_response',response)
                        except Exception: pass
            finally:
                sync_trace()
                self._active.release()
        return response


def main(args=None):
    from rclpy.executors import MultiThreadedExecutor
    rclpy.init(args=args)
    node = JointOperationPrepareNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
