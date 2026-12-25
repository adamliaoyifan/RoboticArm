"""Selected map, perception, MoveIt scene, vacuum and native ports for one operation.

Owned payload scene diffs and release-time empty-authority invalidation are
coordinated here. The selected mapper owns all occupancy/provenance writes;
this module has no global planning or controller API.
"""
from dataclasses import asdict, dataclass, replace
import copy
import hashlib
import json
import math
from pathlib import Path
import threading
import time

from luggage_planning.attachment.attachment_provider import MeasuredAttachmentProvider
from luggage_planning.joint_operation.actual_contact import FrozenActualContactPort, RetainedContactObservation
from luggage_planning.joint_operation.attachment import StationaryOperationAttachmentPort
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.contracts import OperationIdentity, OPERATION_JOINTS
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.map_source import map_source_from_message, OperationMapRefresh, OperationMapSource
from luggage_planning.joint_operation.map_inputs import operation_map_port
from luggage_planning.joint_operation.support_parameters import node_support_settings, require_support_elevation
from luggage_packing.continuous_support import CONTINUOUS
from .settlement import DEFAULT_SETTLEMENT_LIMIT_M, checked_interval
from luggage_mapping.snapshot import same_native_collision_content
from luggage_mapping.constraint_reuse import compare_motion_constraints
from luggage_planning.joint_operation.revalidation import NativeOperationRevalidationPort
from luggage_planning.joint_operation.scenes import build_operation_scenes, _reset_payload_contacts
from luggage_planning.joint_operation.motion import MeasuredJointSample
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot, proposal_scene_hash
from luggage_planning.placement_prior.requests import admit_placement_targets
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_planning.place.waypoint_generator import PLACE_RELEASE_GAP_M


# Compatibility export; transport ownership lives in the focused RPC module.
from luggage_planning.joint_operation.rpc import OperationRpc


@dataclass(frozen=True)
class SettlementBinding:
    plan_digest: str
    candidate_id: str
    geometry_digest: str
    requested: Transform
    released: Transform
    gap_m: float
    support_settings_json: str
    elevation_digest: str
    snapshot_identity: tuple
    map_source: OperationMapSource


@dataclass(frozen=True)
class SettlementReceipt:
    binding: SettlementBinding
    interval_m: tuple
    native_validation_id: str


class OperationRuntimePorts:
    def __init__(self, node, *, record):
        from luggage_msgs.srv import CheckPreparedOperationV2, VacuumCommandV2
        from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
        self.node, self.record = node, record
        def param(name, default):
            return (node.get_parameter(name) if node.has_parameter(name)
                    else node.declare_parameter(name,default)).value
        self.map_backend = str(param('map_backend','observer'))
        self.support_settings = node_support_settings(node, self.map_backend)
        from .pipeline_configuration import PipelineConfiguration
        self.pipeline = PipelineConfiguration(str(param('pipeline_mode', 'reference')))
        self.revision = str(param('frame_scene_revision',''))
        self.model = EndpointModel(param('robot_description',''),param('robot_description_semantic',''),
            position_tolerance_m=param('endpoint_position_tolerance_m',.002),
            orientation_tolerance_rad=param('endpoint_orientation_tolerance_rad',.02))
        if not self.revision:raise ValueError('EXPLICIT_OPERATION_SCENE_REVISION_REQUIRED')
        self.container = Transform(param('container_translation',[float('nan')]*3),
                                   param('container_quaternion_xyzw',[float('nan')]*4))
        from luggage_description.operation_ratios import MIN_SUPPORT_RATIO, checked_ratio
        from rcl_interfaces.msg import ParameterDescriptor

        def fixed_ratio(name, default):
            if node.has_parameter(name):
                return node.get_parameter(name).value
            return node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        self.min_support_ratio = checked_ratio('min_support_ratio', fixed_ratio('min_support_ratio', MIN_SUPPORT_RATIO))
        self.release_observation_min_ratio = checked_ratio('post_place_min_coverage_ratio',
            fixed_ratio('release_observation_min_ratio', 1.0))
        self.margin = float(param('collision_margin_m',0.))
        self.vertical_margin = float(param('vertical_collision_margin_m',self.margin))
        from luggage_planning.joint_operation.preparation_profile import (
            DEFAULT_ACCELERATION_SCALE, DEFAULT_VELOCITY_SCALE,
            DEFAULT_MAX_PREPARATION_BUDGET_S, execution_observation_age_limit_ns)
        self.contact_admission_max_age_ns = execution_observation_age_limit_ns(
            float(param('max_preparation_budget_s',DEFAULT_MAX_PREPARATION_BUDGET_S)))
        self.start_tolerance = float(param('start_tolerance_rad',.01))
        self.slot_limit = int(param('geometric_slot_limit',256))
        self.pickup_id = str(param('pickup_object_id','pickup_box'))
        if (not math.isfinite(self.margin) or self.margin<0
                or not math.isfinite(self.vertical_margin) or self.vertical_margin<0
                or not 1<=self.slot_limit<=2048):
            raise ValueError('BOUNDED_OPERATION_GEOMETRY_POLICY_REQUIRED')
        self.rpc = OperationRpc(record)
        from luggage_description.scene_tf_config_utils import load_scene_tf_config
        from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
        scene_config = load_scene_tf_config(param('scene_tf_config',''))
        self.static_world = StaticWorldAdmission(scene_config, self.container,
            mesh_path=str(param('container_collision_mesh','')))
        self.map_port = operation_map_port(node, backend=self.map_backend,
            scene_config=scene_config, param=param, call=self.rpc.call, recorder=record)
        require_support_elevation(self.support_settings, self.map_port)
        self.map_age_limit_ms = self.map_port.max_age_ms
        from .recovery_hold import MAX_RECOVERY_S
        self.hold_limit_s = float(param('recovery_hold_limit_s', MAX_RECOVERY_S))
        if not 0 < self.hold_limit_s <= MAX_RECOVERY_S:
            raise ValueError('INVALID_RECOVERY_HOLD_LIMIT')
        from .spatial_error_policy import load_spatial_sources
        self.settled_spatial_policy,self.settled_spatial_model = load_spatial_sources(
            policy_file=str(param('settled_geometry_policy_file','')),
            calibration_file=str(param('settled_geometry_calibration_file','')),
            canonical=getattr(self.map_port, 'canonical_geometry', False))
        from .vertical_selection import node_policy
        self.vertical_policy = node_policy(param, self.margin, self.vertical_margin)
        self.check_type, self.vacuum_type = CheckPreparedOperationV2, VacuumCommandV2
        service = '/joint_operation/check_prepared'
        if self.vertical_policy is not None:
            if not param('use_sim_time', False):
                raise ValueError('ADAPTIVE_VERTICAL_SIMULATION_ONLY')
            from luggage_msgs.srv import CheckPreparedOperationV3
            self.check_type = CheckPreparedOperationV3
            service += '_v3'
        self.check_client = node.create_client(self.check_type, service)
        self.vacuum_client = node.create_client(VacuumCommandV2,'/vacuum/command_v2')
        self.scene_type, self.apply_type = GetPlanningScene, ApplyPlanningScene
        self.scene_client = node.create_client(GetPlanningScene,'/get_planning_scene')
        self.apply_client = node.create_client(ApplyPlanningScene,'/apply_planning_scene')
        self.contacts = FrozenActualContactPort(node,recorder=record)
        vmax, amax = cartesian_joint_limits(
            float(param('velocity_scale', DEFAULT_VELOCITY_SCALE)),
            float(param('acceleration_scale', DEFAULT_ACCELERATION_SCALE)),
            use_sim_time=param('use_sim_time',False))
        self.native = NativeOperationRevalidationPort(node,self.model,velocity_limits=(vmax,)*6,
            acceleration_limits=(amax,)*6,release_drop_m=PLACE_RELEASE_GAP_M,
            start_tolerance_rad=self.start_tolerance,recorder=record,content_reuse=self.pipeline.reuse)
        from .suffix_prefetch import SuffixPrefetch
        self.prefetch_job = SuffixPrefetch()
        self.hardware = self.watchdog = None
        self.deadline, self.cancelled = 0., lambda:False
        self._reset_goal_state()

    def _reset_goal_state(self):
        """Reset request data only after runtime admits exclusive new-goal ownership.

        This never resets RPC transport, motion ownership or durable journals.
        Unresolved prior sessions are refused by execute() before open().
        """
        self.prefetch_job.finish(cancel=True)
        if self.native.unresolved():
            raise ValueError('NATIVE_READONLY_WORK_UNRESOLVED')
        self.native.next_request = None
        if self.native.witnesses is not None:
            from .native_witness_cache import NativeWitnessCache
            self.native.witnesses = NativeWitnessCache()
        from .private_scene_reuse import PrivateSceneReuse
        self.private_scenes = PrivateSceneReuse()
        self._last_world_hash = None
        self.plan = self.message = self.observation = self.original_source = None
        self.vertical = None
        self.provider = self.attachment = self.detection = None
        self.actual = self.physical_hold = None
        self.snapshot = self.refresh = self.released_target = None
        self.backup_owned_objects = []
        self.geometry = self.last_map = self.validated = self._last_scene = None
        self.owned_payload = False
        self.released = False
        self.support_params = {}
        self._pending_settlement = self._accepted_settlement = None
        self.released_settlement_interval_m = None
        self.released_settlement_limit_m = DEFAULT_SETTLEMENT_LIMIT_M
        self.cargo_authority = None
        self.pending_retained_authority = None
        self.release_top_gate_source = None
        self.recovery_release = False
        self.finalized = False
        self.retryable_change = False

    def joints(self):
        # The host stores original sensor timestamps and canonical raw winding.
        with self.node._joint_lock:message = copy.deepcopy(self.node._joint_state)
        if message is None:raise ValueError('OPERATION_JOINTS_UNAVAILABLE')
        if len(message.name)!=len(message.position) or len(set(message.name))!=len(message.name):
            raise ValueError('OPERATION_JOINTS_MALFORMED')
        positions = dict(zip(message.name,message.position))
        stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
        velocities = dict(zip(message.name, message.velocity)) if len(message.velocity) == len(message.name) else {}
        return MeasuredJointSample(tuple(positions[name] for name in OPERATION_JOINTS),stamp,stamp>0,
            tuple(velocities[name] for name in OPERATION_JOINTS) if velocities else ())

    @property
    def release_gap_m(self):
        if self.vertical_policy is None:
            return PLACE_RELEASE_GAP_M
        if self.vertical is None:
            raise ValueError('ISSUED_VERTICAL_SELECTION_REQUIRED')
        return self.vertical.release_gap_m

    def _check_owner(self, deadline):
        request = self.check_type.Request(plan=self.message)
        if self.vertical_policy is not None:
            request.policy_digest = self.vertical_policy.digest
        result = self.rpc.call(self.check_client, request, deadline, 'check_prepared')
        if result.current and self.vertical_policy is not None:
            from .vertical_selection import VerticalSelection
            selected = VerticalSelection.from_response(result)
            selected.validate(self.vertical_policy)
            if self.vertical is not None and selected != self.vertical:
                raise ValueError('ISSUED_VERTICAL_REBIND_REFUSED')
        return result

    def check_issued(self, plan):
        # Native suffix revalidation keeps the issued plan; only map evidence
        # changes. Never certify a different argument using our retained wire.
        if self.plan is None or plan != self.plan:
            return False
        result = self._check_owner(self.deadline)
        return (result.current is True and map_source_from_message(result.map_source)==self.original_source
                and result.frozen_observation.binding_sha256==self.observation.binding.digest())

    def open(self, goal, *, deadline, cancelled):
        from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection
        from luggage_perception.frozen_suction_service import binding_from_message
        self._reset_goal_state()
        self.deadline,self.cancelled = deadline,cancelled
        self.rpc.cancelled = cancelled
        self.message = copy.deepcopy(goal.plan)
        checked = self._check_owner(deadline)
        if checked.current is not True:raise ValueError('PREPARED_OWNER_REFUSED:'+checked.reason)
        identity = OperationIdentity(**{name:getattr(self.message,name) for name in OperationIdentity.__dataclass_fields__})
        self.plan = operation_plan_from_message(self.message,identity,self.message.plan_digest)
        if self.vertical_policy is not None:
            from .vertical_selection import VerticalSelection
            self.vertical = VerticalSelection.from_response(checked)
            self.vertical.check_release(self.container, self.plan.world_from_settled_box,
                                        self.plan.world_from_place_box)
            self.record('vertical_selection.json', json.dumps(asdict(self.vertical)).encode())
        if identity.scene_revision!=self.revision or identity.model_sha256!=self.model.model_sha256:
            raise ValueError('OPERATION_RUNTIME_MODEL_OR_SCENE_MISMATCH')
        domain = domain_from_message(goal.top_domain)
        require_matching_detection(domain,goal.detection,generation=identity.generation,
                                   contact_model_hash=identity.contact_model_hash)
        hardware = getattr(self.node, "hardware_epoch", None)
        if hardware is not None:
            epoch = hardware.current
            if epoch is None or epoch.scene_revision != self.revision:
                raise ValueError("HARDWARE_PICKUP_IDENTITY_MISSING")
            epoch.require_observation(goal.detection, (domain.instance_id, domain.generation))
        self.detection = copy.deepcopy(goal.detection)
        self.observation = RetainedContactObservation(binding_from_message(checked.frozen_observation),domain)
        self.original_source = map_source_from_message(checked.map_source)
        from .placement_admission import domain_support
        from luggage_packing.continuous_support import prepared_elevation
        self.support_params = domain_support(domain, self.support_settings, self.min_support_ratio)
        if self.vertical_policy is not None and self.support_params['support_policy'] == CONTINUOUS:
            self.support_params['max_combined_release_drop_m'] = self.vertical_policy.vertical.max_combined_release_drop_m
        self.prepared_elevation = ''
        if (self.vertical_policy is not None or '|support=' in self.plan.candidate_id
                or self.support_settings['support_policy'] == CONTINUOUS):
            self.prepared_elevation = prepared_elevation(self.plan.candidate_id, self.support_params)
        if self.original_source.producer != self.map_backend:
            raise ValueError('OPERATION_MAP_BACKEND_MISMATCH')
        # The user-confirmed operation premise keeps all other cargo/static
        # geometry stationary while this one box moves. A wrist sensor can
        # temporarily look away from ULD. Bound retained map age by this action,
        # never restamp the acquisition or bypass content/epoch revalidation.
        now_ns = self.node.get_clock().now().nanoseconds
        map_stamp = (self.original_source.last_integrated_stamp_ns
                     or self.original_source.initialization_stamp_ns)
        if not 0 < map_stamp <= now_ns:
            raise ValueError('STATIONARY_MAP_ORIGINAL_STAMP_REQUIRED')
        initial_age_ns = now_ns - map_stamp
        retained_age_ns = initial_age_ns + math.ceil(goal.budget_s*1e9)
        if not self.map_port.static_environment:
            self.map_port.max_age_ms = math.ceil(retained_age_ns/1e6)
        self.record('stationary_map_scope.json',json.dumps(dict(
            premise='other_cargo_and_environment_stationary_during_one_operation',
            static_environment=self.map_port.static_environment,
            original_acquisition_or_initialization_stamp_ns=map_stamp,
            scope_open_stamp_ns=now_ns,max_retained_age_ms=self.map_port.max_age_ms,
            wall_deadline=deadline,content_change='full_native_suffix_revalidation',
            physical_collision_detection_available=False),sort_keys=True).encode())
        # Preparation admitted a recent stationary observation, then consumed
        # its bounded watchdog. New-action age and journal replay retention use
        # that SAME composed window, measured from the original acquisition.
        self.provider = MeasuredAttachmentProvider(self.revision,identity.model_sha256,
            max_age_ns=self.contact_admission_max_age_ns)
        if not self.observation_current():raise ValueError('ORIGINAL_OPERATION_OBSERVATION_REFUSED')
        observation_age_ns = self.node.get_clock().now().nanoseconds-domain.stamp_ns
        retained_observation_age_ns = observation_age_ns + math.ceil(goal.budget_s*1e9)
        self.provider = MeasuredAttachmentProvider(self.revision,identity.model_sha256,
            max_age_ns=retained_observation_age_ns)
        self.record('stationary_contact_scope.json',json.dumps(dict(
            original_acquisition_stamp_ns=domain.stamp_ns,
            initial_admission_age_ns=observation_age_ns,
            initial_admission_max_age_ns=self.contact_admission_max_age_ns,
            max_retained_age_ns=retained_observation_age_ns,wall_deadline=deadline,
            premise='stationary_until_seal_then_fixed_actual_grasp',
            renews_acquisition=False),sort_keys=True).encode())
        self.attachment = StationaryOperationAttachmentPort(self.provider,self.contacts,
            certificate_current=self.check_issued,now_ns=lambda:self.node.get_clock().now().nanoseconds,
            recorder=self.record)
        if not self.observation_current():raise ValueError('ORIGINAL_OPERATION_OBSERVATION_REFUSED')
        self.capture()
        from luggage_planning.joint_operation.candidates import admit_pickup_association
        admit_pickup_association(self.snapshot,self.observation.domain,self.pickup_id)
        self.backup_owned_objects = copy.deepcopy([obj for obj in self._last_scene.world.collision_objects
                                                  if obj.id==self.pickup_id])
        self.apply_phase('pick',self.plan.predicted_attachment)
        return self.plan

    def observation_current(self):
        domain = self.observation.domain
        hardware = getattr(self.node, "hardware_epoch", None)
        if hardware is not None and hardware.identity != (domain.instance_id, domain.generation):
            return False
        age = self.node.get_clock().now().nanoseconds-domain.stamp_ns
        if not 0<=age<=self.provider.max_age_ns:
            self.record('contact_age_refused.json',json.dumps(dict(
                original_stamp_ns=domain.stamp_ns,age_ns=age,
                max_age_ns=self.provider.max_age_ns),sort_keys=True).encode())
            return False
        retained = self.contacts.retain(domain,self.detection,request_id=self.plan.identity.request_id,
            observation_id=self.plan.identity.observation_id,expected_observation=self.observation,
            deadline=self.deadline,cancelled=self.cancelled)
        return retained.retained is True

    def scene(self, *, deadline=None):
        from moveit_msgs.msg import PlanningSceneComponents as C
        request = self.scene_type.Request()
        request.components.components = (C.SCENE_SETTINGS|C.ROBOT_STATE|C.ROBOT_STATE_ATTACHED_OBJECTS|
            C.WORLD_OBJECT_NAMES|C.WORLD_OBJECT_GEOMETRY|C.OCTOMAP|C.TRANSFORMS|
            C.ALLOWED_COLLISION_MATRIX|C.LINK_PADDING_AND_SCALING)
        scene = self.rpc.call(self.scene_client,request,self.deadline if deadline is None else deadline,'current_scene').scene
        if scene.is_diff or scene.robot_state.is_diff:raise ValueError('FULL_OPERATION_SCENE_REQUIRED')
        return self.static_world.admit(scene)

    def capture(self, *, require_latest=False, deadline=None, retry_lost_handle=None):
        started = time.monotonic()
        # Post-release refreshes spend one read unless the settled-view
        # reader explicitly reserves a second lease from its allowance.
        retry = not self.released if retry_lost_handle is None else retry_lost_handle
        current = self.map_port.capture(scene_revision=self.revision,request_id=self.plan.identity.request_id,
            expected_epoch=self.original_source.epoch,expected_revision=None,
            deadline=self.deadline if deadline is None else min(self.deadline, deadline),
            require_latest=require_latest,
            **(dict(retry_lost_handle=retry) if self.map_backend == 'observer' else {}))
        map_done = time.monotonic()
        baseline = self.scene() if deadline is None else self.scene(deadline=min(self.deadline, deadline))
        world_done = time.monotonic()
        before_hits = self.private_scenes.hits
        settings = dict(collision_margin_m=self.margin,
            vertical_collision_margin_m=self.vertical_margin,
            active_cargo_alias=((self.cargo_authority.geometry.object_id,self.pickup_id)
                if self.cargo_authority is not None and not self.finalized else None))
        world_hash = proposal_scene_hash(baseline) if self.pipeline.reuse else None
        if self.pipeline.reuse:
            snapshot = self.private_scenes.build(current,baseline,self.model.model_sha256,
                self.container,world_hash=world_hash,**settings)
        else:
            snapshot = build_private_snapshot(current.surface,baseline,self.model.model_sha256,
                self.container,volume=current.volume,**settings)
        refresh = OperationMapRefresh(self.original_source,current.source,
                                      hashlib.sha256(current.surface.record_json).hexdigest())
        if not refresh.admits(self.plan.identity,snapshot):raise ValueError('OPERATION_MAP_SOURCE_RESET_OR_REBOUND')
        self.last_map,self.snapshot,self.refresh,self._last_scene = current,snapshot,refresh,baseline
        if self.pipeline.reuse:
            self._last_world_hash = world_hash
        finished = time.monotonic()
        self.record('execution_capture_timing.json', json.dumps(dict(
            started_monotonic_s=started, finished_monotonic_s=finished,
            map_s=map_done-started, world_s=world_done-map_done, private_scene_s=finished-world_done,
            private_scene_reused=self.private_scenes.hits>before_hits,
            map_revision=current.source.map_revision,
            page_cache_hits=getattr(self.map_port, 'page_cache_hits', 0))).encode())
        return current

    @staticmethod
    def same_collision_map(a,b):
        """Native collision data only; source/age admission stays with its owner."""
        return same_native_collision_content(a,b)

    def source_current(self, snapshot, geometry):
        """Verify certificate, observation, attachment, map lifecycle and static world.

        Each leg runs fresh native collision and support certification in
        validate() against a freshly captured map. Routine live-sensor voxel
        updates within the same valid map epoch do not revoke that freshly
        certified leg (2026-12-11 ruling: no per-voxel SHA equality gate).
        """
        self.retryable_change=False
        if not self.check_issued(self.plan) or not self.observation_current():return False
        if geometry is not None and not self.released:
            self.provider.expire_stale(self.plan.identity.request_id,self.node.get_clock().now().nanoseconds)
            if self.provider.latest_record(self.plan.identity.request_id).evidence_digest!=self.actual.evidence.digest():return False
        return self.map_and_world_current(snapshot)

    def map_and_world_current(self, snapshot, *, require_fresh=False):
        checked = self.last_map
        lifecycle_check = getattr(self.map_port, 'check_source_lifecycle', None)
        if callable(lifecycle_check):
            current_source = lifecycle_check(scene_revision=self.revision,
                expected_epoch=self.original_source.epoch, deadline=self.deadline,
                **({'require_fresh': True} if require_fresh else {}))
            surface_hash = (snapshot.surface_content_hash
                            or hashlib.sha256(checked.surface.record_json).hexdigest())
        else:
            current = self.map_port.capture(scene_revision=self.revision,
                request_id=self.plan.identity.request_id,
                expected_epoch=self.original_source.epoch, expected_revision=None,
                deadline=self.deadline, require_latest=False)
            current_source = current.source
            surface_hash = hashlib.sha256(current.surface.record_json).hexdigest()
        refresh = OperationMapRefresh(self.original_source, current_source, surface_hash)
        probe = replace(snapshot, map_revision=current_source.map_revision,
                        surface_content_hash=refresh.surface_record_sha256)
        source_admitted = refresh.admits(self.plan.identity, probe)
        checked_world = (self._last_world_hash if self.pipeline.reuse
                         else proposal_scene_hash(self._last_scene))
        world_equal = proposal_scene_hash(self.scene()) == checked_world
        self.retryable_change = source_admitted and not world_equal
        self.record('current_source_verdict.json', json.dumps(dict(
            policy='lifecycle_and_world',
            source_admitted=source_admitted,
            world_equal=world_equal,
            checked_revision=checked.source.map_revision,
            current_revision=current_source.map_revision), sort_keys=True).encode())
        return source_admitted and world_equal

    def _requires_settlement(self):
        return (getattr(self, 'support_params', {}).get('support_policy') == CONTINUOUS
                or getattr(self, 'support_settings', {}).get('support_policy') == CONTINUOUS)

    def _settlement_binding(self, snapshot, geometry, requested, released):
        return SettlementBinding(self.plan.plan_digest, self.plan.candidate_id, geometry.digest(),
            requested, released, self.release_gap_m,
            json.dumps(self.support_params, sort_keys=True, allow_nan=False),
            self.last_map.volume.elevation_evidence_digest, snapshot.identity, self.last_map.source)

    def settled_admission(self,snapshot,geometry,settled,*,stage=None,**kwargs):
        def record_verdict(verdict):
            self.record('settled_box_admission.json', json.dumps(dict(
                schema='settled_box_admission_v1', map_source=asdict(self.last_map.source),
                geometry_digest=geometry.digest(), verdict=verdict), sort_keys=True).encode())
            if stage is not None and not self.released and verdict['accepted']:
                stage(snapshot, geometry, settled, kwargs['released_box_target'], verdict)
        if self.released:
            # Release follows the successful pre-release check. Native retreat
            # still includes both current map obstacles and the released world box.
            canonical = getattr(self, 'cargo_authority', None) is not None
            released_box_target = kwargs.get('released_box_target')
            # Layout admits the requested slot; canonical release binds the
            # FK-derived box actually used by native collision phases. Never
            # compare these two different meanings or loosen their tolerances.
            nominal_matches = (not canonical or settled == self.plan.world_from_settled_box)
            compared_target = released_box_target if canonical else settled
            accepted = nominal_matches and self.released_target == compared_target
            record_verdict(dict(accepted=accepted, reason=None if accepted else 'released_target_mismatch',
                policy='canonical_released_geometry' if canonical else 'bound_released_target',
                nominal_target_matches=nominal_matches,
                requested_slot=asdict(settled),
                bound_released_target=asdict(self.released_target),
                compared_released_target=(asdict(compared_target) if compared_target is not None else None)))
            return accepted
        target = self.container.inverse().compose(settled)
        if getattr(self, 'prepared_elevation', ''):
            current = self.last_map
            if (current.source == self.original_source and
                    current.volume.elevation_evidence_digest != self.prepared_elevation):
                raise ValueError('ELEVATION_LEASE_MISMATCH')
        return admit_placement_targets(self.last_map.surface,geometry.measured_dimensions_wdh,
            (target,),volume=self.last_map.volume,on_verdict=record_verdict,geometry=geometry,
            support_params=getattr(self, 'support_params', None),
            release_gap_m=self.release_gap_m,
            obstacle_margin_xyz=(self.margin,self.margin,self.vertical_margin))[0]

    def readonly_unresolved(self):
        return self.native.unresolved()

    def reconcile_readonly(self):
        return self.native.reconcile_late()

    def prefetch_after_dispatch(self, index):
        if self.pipeline.prefetch and self.native.next_request is not None:
            self.prefetch_job.start(lambda limit, stop: self.native.prefetch_next(
                index, deadline=limit, cancelled=stop), deadline=self.deadline,
                cancelled=self.cancelled)

    def finish_action(self):
        self._pending_settlement = self._accepted_settlement = None
        self.prefetch_job.finish(cancel=True)

    def finish_place_motion(self, motion):
        # Dispatch performs one last source check after native validation.
        # A failed dispatch, retry or controller failure consumes the attempt.
        receipt, self._pending_settlement = self._pending_settlement, None
        self._accepted_settlement = (receipt if motion.submitted and motion.terminal
                                     and motion.success and not self.cancelled() else None)

    def validate(self,index):
        self._pending_settlement = self._accepted_settlement = None
        self.prefetch_job.finish()
        self.retryable_change=False
        self.capture()
        geometry = None if index<2 else self.geometry
        def actual_contact(*args,**kwargs):
            result = self.contacts.check(self.observation,identity=self.plan.identity,geometry=geometry,
                deadline=self.deadline,cancelled=self.cancelled)
            return result.checked is True and result.accepted is True
        bind = index == 4 and self._requires_settlement()
        staged = None

        def stage(snapshot, actual, requested, released, verdict):
            nonlocal staged
            binding = self._settlement_binding(snapshot, actual, requested, released)
            interval = verdict.get('predicted_settlement_interval_m')
            if (staged is not None or snapshot is not self.snapshot or actual is not geometry
                    or requested != self.plan.world_from_settled_box or released is None
                    or verdict.get('support_model') != CONTINUOUS or interval is None
                    or not binding.elevation_digest
                    or verdict.get('elevation_evidence_digest') != binding.elevation_digest):
                raise ValueError('SETTLEMENT_ADMISSION_MISMATCH')
            limit = self.support_params['support_thresholds']['max_predicted_settlement_m']
            staged = (binding, checked_interval(interval, limit))

        def admit(*args, **kwargs):
            return self.settled_admission(*args, stage=stage if bind else None, **kwargs)

        self.validated = self.native.validate(self.plan,expected_identity=self.plan.identity,
            expected_digest=self.plan.plan_digest,snapshot=self.snapshot,pickup_object_id=self.pickup_id,
            next_leg_index=index,actual_joints=self.joints().positions,geometry=geometry,
            certificate_current=self.check_issued,source_current=self.source_current,
            admit_actual_contact=actual_contact,admit_settled_box=admit,
            deadline=self.deadline,cancelled=self.cancelled,map_refresh=self.refresh,
            vertical=self.vertical)
        self.record('native_suffix_verdict.json',json.dumps(dict(index=index,
            accepted=self.validated.receipt.accepted,reason=self.validated.receipt.reason,
            native_validation_id=self.validated.native_validation_id,
            scene_sha256=self.validated.current_scene_sha256,
            map_revision=self.last_map.source.map_revision),sort_keys=True).encode())
        receipt = self.validated.receipt
        if bind and receipt.accepted and not self.cancelled() and time.monotonic() < self.deadline:
            if (staged is None or receipt.next_leg_index != index
                    or receipt.identity != self.plan.identity or receipt.certificate_id != self.plan.certificate_id
                    or receipt.plan_digest != staged[0].plan_digest
                    or receipt.attachment_geometry_digest != staged[0].geometry_digest
                    or not self.validated.native_validation_id):
                raise ValueError('SETTLEMENT_RECEIPT_MISMATCH')
            self._pending_settlement = SettlementReceipt(*staged, self.validated.native_validation_id)
        return self.validated

    def apply_phase(self,phase,geometry):
        from moveit_msgs.msg import PlanningScene
        from rclpy.serialization import serialize_message,deserialize_message
        from luggage_planning.joint_operation.scenes import owned_payload_diff
        from luggage_planning.joint_operation.revalidation import settled_box_from_release
        live = self.scene()
        if any(item.object.id!=self.pickup_id for item in live.robot_state.attached_collision_objects):
            raise ValueError('UNEXPECTED_EXTERNAL_ATTACHMENT')
        baseline = copy.deepcopy(live)
        baseline.robot_state.attached_collision_objects=[]
        snapshot = replace(self.snapshot,scene_cdr=serialize_message(baseline))
        settled = (settled_box_from_release(self.model,self.plan,geometry,self.container,self.release_gap_m)
                   if phase=='retreat' else self.plan.world_from_settled_box)
        phases = build_operation_scenes(snapshot,pickup_object_id=self.pickup_id,geometry=geometry,
            world_from_pick_box=self.plan.world_from_pick_box,
            world_from_settled_box=settled)
        desired = deserialize_message(phases.for_phase(phase).scene_cdr,PlanningScene)
        if phase == 'retreat' and self.cargo_authority is not None:
            from luggage_planning.placement_prior.cargo_scene import collision_object, validate_object
            world = self.cargo_authority.transformed('world',self.container.translation,self.container.quaternion_xyzw)
            owned = [obj for obj in desired.world.collision_objects if obj.id == self.pickup_id]
            if len(owned) != 1:
                raise ValueError('RELEASED_CARGO_SCENE_MISSING')
            validate_object(owned[0],world,alias=self.pickup_id)
            desired.world.collision_objects = [obj for obj in desired.world.collision_objects
                if obj.id != self.pickup_id] + [collision_object(world,alias=self.pickup_id)]
        diff = owned_payload_diff(live,desired,self.pickup_id)
        from luggage_planning.motion.scene_write_scope import require_scene_scope
        require_scene_scope(diff,allowed_world={self.pickup_id},allowed_attached={self.pickup_id},allow_acm=True)
        result = self.rpc.call(self.apply_client,self.apply_type.Request(scene=diff),self.deadline,'owned_payload_scene')
        if result.success is not True:raise ValueError('OWNED_PAYLOAD_SCENE_REFUSED')
        self.owned_payload=True
        self.last_owned_world = copy.deepcopy([obj for obj in desired.world.collision_objects if obj.id==self.pickup_id])
        if phase=='retreat' and self.cargo_authority is not None:
            from .cargo_transition import verify_publication
            verify_publication(self,self.cargo_authority,alias=self.pickup_id)

    def vacuum_request(self,enable):
        from luggage_planning.place.place_service import pose_message
        request = self.vacuum_type.Request(enable=enable,request_id=self.plan.identity.request_id,
            scene_revision=self.revision,box_id=self.plan.identity.box_id,generation=self.plan.identity.generation)
        if enable:
            request.measured_box=copy.deepcopy(self.detection)
            box = self.plan.world_from_pick_box
            request.box_pose=pose_message(dict(contract_version=2,kind='pose',frame_id='world',length_unit='m',
                stamp_ns=self.plan.identity.observation_stamp_ns,time_basis='acquisition',
                scene_revision=self.revision,request_id=self.plan.identity.request_id,
                reference='box_center',orientation_semantics='box_axis_pi',
                position=box.translation,quaternion_xyzw=box.quaternion_xyzw))
        return request

    def attach(self):
        request = self.vacuum_request(True)
        result = self.rpc.call(self.vacuum_client,request,self.deadline,'confirm_attachment')
        if result.success and self.watchdog:
            self.watchdog.arm(self.plan.identity.request_id, 'pick_lift',
                              self.hardware.profile.controller_session)
        self.actual = self.attachment.qualify(self.plan,self.observation,self.detection,request,result,
                                            deadline=self.deadline,cancelled=self.cancelled)
        self.geometry=self.actual.geometry
        if self.watchdog:
            from .recovery_hold import PhysicalHold
            try:
                self.physical_hold = PhysicalHold.freeze(self.plan, self.actual,
                    self.hardware.profile.controller_session,
                    self.watchdog.reading(self.plan.identity.request_id),
                    self.node.get_clock().now().nanoseconds, self.hold_limit_s)
            except ValueError as error:
                # Lack of V2 qualification grants no new authority and does
                # not change the existing operation or V1 acquisition window.
                self.record('recovery_unqualified', str(error).encode())
            else:
                self.record('recovery_hold.json', json.dumps(asdict(self.physical_hold)).encode())
        self.apply_phase('carry',self.geometry)
        return self.actual

    def require_recovery_calibration(self):
        from luggage_description.scene_tf_config_utils import resolve_scene_tf_config_path
        from luggage_description.runtime_identity import scene_revision_from_path
        path = resolve_scene_tf_config_path(self.node.get_parameter('scene_tf_config').value or None)
        identity = self.plan.identity
        epoch = self.node.hardware_epoch.current
        if (epoch is None or epoch.identity != (self.observation.domain.instance_id, identity.generation)
                or epoch.scene_revision != self.revision or identity.scene_revision != self.revision
                or self.node.get_parameter('frame_scene_revision').value != self.revision
                or scene_revision_from_path(path) != self.revision
                or self.model.model_sha256 != identity.model_sha256):
            raise ValueError('RECOVERY_CALIBRATION_OR_ARRIVAL_CHANGED')

    def release_vacuum(self, deadline, name, *, before_send=None):
        request = self.vacuum_request(False)
        def command():
            if before_send is not None:
                return self.rpc.call(self.vacuum_client, request, deadline, name, before_send=before_send)
            return self.rpc.call(self.vacuum_client, request, deadline, name)
        if getattr(self, 'watchdog', None):
            if not self.controller_terminal():
                raise ValueError('RELEASE_DURING_MOTION')
            return self.watchdog.release(self.plan.identity.request_id, command)
        return command()

    def release(self):
        from .revalidation import settled_box_from_release
        accepted = getattr(self, '_accepted_settlement', None)
        self._accepted_settlement = self._pending_settlement = None
        continuous = self._requires_settlement()
        canonical = getattr(self.map_port, 'canonical_geometry', False)
        requested = self.plan.world_from_settled_box
        if continuous and accepted is None:
            raise ValueError('SETTLEMENT_RECEIPT_REQUIRED')
        if canonical or continuous:
            released = settled_box_from_release(self.model, self.plan, self.geometry,
                                                self.container, self.release_gap_m)
        if accepted is not None:
            if (not continuous or self.cancelled() or time.monotonic() >= self.deadline
                    or accepted.native_validation_id != self.validated.native_validation_id
                    or accepted.binding != self._settlement_binding(
                        self.snapshot, self.geometry, requested, released)):
                raise ValueError('SETTLEMENT_RECEIPT_MISMATCH')
        result = self.release_vacuum(self.deadline, 'confirm_release')
        if result.success is not True:return False
        self.released=True
        self.released_settlement_interval_m = accepted.interval_m if accepted else None
        if accepted:
            self.released_settlement_limit_m = self.support_params['support_thresholds']['max_predicted_settlement_m']
        self.release_stamp_ns=self.node.get_clock().now().nanoseconds
        self.released_target = released if canonical else requested
        if canonical:
            from .cargo_transition import publish_pending_release
            publish_pending_release(self)
        if getattr(getattr(self, 'original_source', None), 'verified_empty_sha256', ''):
            from luggage_planning.joint_operation.release_map_invalidation import invalidate_released_region
            invalidate_released_region(self.map_port, self.original_source, self.geometry,
                self.container.inverse().compose(self.released_target), deadline=self.deadline,
                **self._released_prediction())
        return True


    def finalize_world(self):
        """Retain released cargo under a unique ID, or restore untouched pickup.

        Legacy mode changes collision-world bookkeeping only. Canonical mode
        coordinates the O-owned phase CAS and matching scene publication;
        neither path claims an observed placement. No attached load can enter this path.
        """
        if not self.owned_payload or self.finalized:return
        from moveit_msgs.msg import PlanningScene, CollisionObject
        live = self.scene()
        if live.robot_state.attached_collision_objects:
            raise ValueError('CANNOT_FINALIZE_ATTACHED_PAYLOAD')
        if self.cargo_authority is not None:
            from .cargo_transition import reconcile_retained_release
            if reconcile_retained_release(self, live):
                return
        owned = [obj for obj in live.world.collision_objects if obj.id==self.pickup_id]
        from luggage_planning.joint_operation.scenes import same_payload_object
        if (len(owned)!=1 or len(self.last_owned_world)!=1
                or not same_payload_object(owned[0],self.last_owned_world[0])):
            raise ValueError('OWNED_WORLD_OBJECT_CHANGED')
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff=True
        diff.world.collision_objects=[CollisionObject(id=self.pickup_id,operation=CollisionObject.REMOVE)]
        if self.released:
            identifier='joint-operation-placed:'+self.plan.plan_digest
            if any(obj.id==identifier for obj in live.world.collision_objects):
                raise ValueError('RELEASED_WORLD_ID_ALREADY_OWNED')
            if self.cargo_authority is not None:
                from .cargo_transition import publish_retained_release
                retained=[publish_retained_release(self)]
            else:
                retained=copy.deepcopy(owned)
                for obj in retained:obj.id=identifier
            diff.world.collision_objects.extend(retained)
        else:diff.world.collision_objects.extend(self.backup_owned_objects)
        from luggage_planning.motion.scene_write_scope import require_scene_scope
        require_scene_scope(diff,allowed_world={self.pickup_id,'joint-operation-placed:'+self.plan.plan_digest})
        if not self.rpc.call(self.apply_client,self.apply_type.Request(scene=diff),
                             self.deadline,'finalize_owned_world').success:
            raise ValueError('FINALIZE_OWNED_WORLD_REFUSED')
        if self.pending_retained_authority is not None:
            from .cargo_transition import verify_publication
            verify_publication(self,self.pending_retained_authority)
        self.finalized=True
        if self.pending_retained_authority is not None:
            self.cargo_authority = self.pending_retained_authority

    def _released_prediction(self):
        if getattr(self, 'recovery_release', False):
            return {}
        interval = getattr(self, 'released_settlement_interval_m', None)
        if interval is None:
            if self._requires_settlement():
                raise ValueError('SETTLEMENT_RECEIPT_REQUIRED')
            return {}
        return dict(predicted_settlement_interval_m=interval,
                    max_predicted_settlement_m=self.released_settlement_limit_m)

    def observed_target(self, captured):
        """Confirm measured released-top coverage, without filling missing cells.

        The observation threshold is independent of placement support.
        The next placement still checks the complete map hard gates.
        Unconfigured consumers retain historical full-rectangle coverage.
        """
        from luggage_planning.joint_operation.release_coverage import release_coverage
        target=self.container.inverse().compose(self.released_target or self.plan.world_from_settled_box)
        # Additive measured channel from the capture's confirmation record
        # (cargo_grid.md); absent on old captures, comparison-only here.
        confirmation=captured.surface.confirmation()
        coverage=release_coverage(captured.surface.record(),target,self.geometry.measured_dimensions_wdh,
            min_observed_ratio=getattr(self,"release_observation_min_ratio",1.),
            measured_top=confirmation.get('measured_top_z_container'),
            elevation_stats=confirmation.get('elevation_stats_v1'),
            release_stamp_ns=self.release_stamp_ns, **self._released_prediction())
        self.last_release_coverage=coverage
        return coverage['accepted'],coverage['expected_columns']

    def adopt_observed_release(self,settled_view_stamp_ns,*,explore=None):
        if not self.released:raise ValueError('POST_RELEASE_OBSERVATION_WITHOUT_RELEASE')
        def record_coverage(capture, accepted, final):
            coverage = self.last_release_coverage
            self.record('observed_release.json', json.dumps(dict(accepted=accepted, final=final,
                sample_columns=last_count, matched_columns=coverage['matched_columns'],
                min_observed_ratio=coverage['min_observed_ratio'], observed_ratio=coverage['observed_ratio'],
                predicted_settlement_interval_m=coverage.get('predicted_settlement_interval_m'),
                midpoint_top_z_container=coverage.get('midpoint_top_z_container'),
                settled_view_stamp_ns=settled_view_stamp_ns, release_stamp_ns=self.release_stamp_ns,
                actual_acquisition_stamp_ns=capture.source.last_integrated_stamp_ns,
                source=asdict(capture.source)), sort_keys=True).encode())

        last_count=0
        baseline=None
        while time.monotonic()<self.deadline and not self.cancelled():
            captured=self.capture(retry_lost_handle=True)
            if baseline is None:baseline=captured
            if self.cancelled() or time.monotonic() >= self.deadline:
                break
            fresh = (captured.source.last_integrated_stamp_ns >= settled_view_stamp_ns
                     and captured.source.last_integrated_stamp_ns > self.release_stamp_ns)
            # With exploration enabled the initial read counts toward the same
            # three-read allowance. Only the explorer waits for acquisition.
            if explore is not None or fresh:
                accepted,last_count=self.observed_target(captured)
                if explore is not None or not accepted:
                    record_coverage(captured, fresh and accepted, False)
                if explore is not None or accepted:
                    # Top acceptance is terminal. Qualification never asks for
                    # another view; failed candidates cannot reopen this phase.
                    observed=explore(captured,settled_view_stamp_ns) if explore is not None else captured
                    top_ok,last_count = self.observed_target(observed)
                    if (self.cancelled() or time.monotonic() >= self.deadline or not top_ok
                            or observed.source.last_integrated_stamp_ns < settled_view_stamp_ns
                            or observed.source.last_integrated_stamp_ns <= self.release_stamp_ns):
                        raise ValueError('RETURNED_RELEASE_OBSERVATION_NOT_QUALIFIED')
                    record_coverage(observed, True, True)
                    self.release_top_gate_source = observed.source
                    from .released_geometry_evidence import record_released_geometry_evidence
                    record_released_geometry_evidence(baseline,observed,settled_view_stamp_ns,
                        qualify_transitions=getattr(self.map_port,'qualified_free_transitions',None),
                        record=self.record, qualify_geometry=(self.qualify_settled
                            if getattr(self,'cargo_authority',None) is not None else None))
                    if (getattr(self,'cargo_authority',None) is not None
                            and self.cargo_authority.geometry.phase == 'settled'):
                        # Read the new coherent version; never request another view.
                        return self.capture()
                    return observed
            time.sleep(.01)
        reason='POST_RELEASE_OBSERVATION_NOT_EVALUATED' if last_count==0 else 'POST_RELEASE_TARGET_NOT_OBSERVED'
        raise ValueError(reason)

    def qualify_settled(self, observed, temporal):
        from .settled_geometry import estimate_settled_top_container, qualify_settled_geometry
        from .cargo_transition import publish_settled_release
        estimate = estimate_settled_top_container(self.cargo_authority, observed, **self._released_prediction())
        policy=getattr(self,'settled_spatial_policy',None)
        spatial=policy.bind(observed.source,temporal) if policy is not None else self.settled_spatial_model
        result = qualify_settled_geometry(self.cargo_authority, observed, temporal,
            spatial, top_accepted=self.release_top_gate_source == observed.source,
            stopped=lambda:self.cancelled() or time.monotonic()>=self.deadline)
        if result.proof:
            self.record('settled_geometry_proof.json',json.dumps(result.proof,
                sort_keys=True,separators=(',', ':'),allow_nan=False).encode())
        if result.reason == 'CARGO_ENCLOSURE_CONTRADICTION':
            raise ValueError(result.reason)
        if result.qualified:
            try:
                publish_settled_release(self,result.authority,observed.source,result.proof)
            except RuntimeError as error:
                from .cargo_transition import OPTIONAL_PROOF_REFUSALS
                reason=str(error).removeprefix('APPLY_CARGO_GEOMETRY:')
                if reason not in OPTIONAL_PROOF_REFUSALS:
                    raise
                # An ordinary newer sensor map invalidates this optional proof.
                # The native CAS published nothing; keep the prior bound.
                result = replace(result,authority=self.cargo_authority,qualified=False,
                    reason=reason)
        self.record('settled_geometry_qualification.json',json.dumps(dict(
            qualified=result.qualified, reason=result.reason, authority=result.authority.record(),
            settled_top_estimate_container=estimate, spatial_basis=result.spatial_basis,
            sensor_calibration_verified=result.qualified and result.spatial_basis=='calibrated',
            policy_sha256=policy.digest() if policy is not None else '',
            requested_error_bound_xyz_m=list(spatial.error_bound_xyz_m) if spatial is not None and hasattr(spatial,'error_bound_xyz_m') else None,
            qualification_id=result.authority.geometry.qualification_id),
            sort_keys=True,allow_nan=False).encode())
        return result
