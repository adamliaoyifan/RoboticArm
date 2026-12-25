"""Rebuild the native collision check for each admitted suffix of an issued plan."""
from copy import deepcopy
from hashlib import sha256
import json
import math
import re

from accept_simulation import require
from chain_records import decode_cdr, read_payload
from chain_scene import ExecutionScenes
from luggage_description.payload_geometry.transport import geometry_from_message
from luggage_msgs.srv import ValidateRouteV2, VacuumCommandV2
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.certification import EndpointModel, _valid_response, _wire_leg
from luggage_planning.joint_operation.contracts import OperationIdentity
from luggage_planning.joint_operation.native_witness_cache import geometric_request_key
from luggage_planning.joint_operation.pickup_departure import bind_departure_leg, lift_reference_from_plan
from luggage_planning.joint_operation.pipeline_configuration import PipelineConfiguration
from luggage_planning.joint_operation.preparation_profile import DEFAULT_ACCELERATION_SCALE, DEFAULT_VELOCITY_SCALE
from luggage_planning.joint_operation.revalidation import settled_box_from_release
from luggage_planning.joint_operation.scenes import validate_phase_payloads
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_planning.placement_prior.contracts import Transform


def _prefetch_responses(records):
    active = False
    for row in records:
        name = row['file'][6:-3]
        if name == 'motion_acceptance':
            active = True
        elif name == 'execution_capture_timing.json':
            active = False
        elif active and name == 'response':
            yield row['file']
            active = False


class SuffixReplay:
    def __init__(self, folder, plan, profile, records):
        def payload(name):
            row, = (r for r in records if r['file'][6:] == name+'.gz')
            return read_payload(folder, row)

        runtime = folder.parents[1]
        self.model = EndpointModel((runtime/'robot.urdf').read_text(), (runtime/'robot.srdf').read_text(),
            position_tolerance_m=profile.get('endpoint_position_tolerance_m', .002),
            orientation_tolerance_rad=profile.get('endpoint_orientation_tolerance_rad', .02))
        require(self.model.model_sha256 == plan.model_sha256, 'CONTROLLER_SUFFIX_MODEL')
        identity = OperationIdentity(**{k: getattr(plan, k) for k in OperationIdentity.__dataclass_fields__})
        self.issued = operation_plan_from_message(plan, identity, plan.plan_digest)
        self.legs = [_wire_leg(leg) for leg in self.issued.legs]
        self.lift = lift_reference_from_plan(self.model, self.issued)
        self.pickup_id = profile.get('pickup_object_id', 'pickup_box')
        self.limits = cartesian_joint_limits(
            float(profile.get('velocity_scale', DEFAULT_VELOCITY_SCALE)),
            float(profile.get('acceleration_scale', DEFAULT_ACCELERATION_SCALE)), use_sim_time=True)
        path = runtime/'prepare'/'cpp'/sha256(plan.request_id.encode()).hexdigest()/'input.json'
        self.container = Transform(**json.loads(path.read_bytes())['geometry']['world_from_container'])
        self.release_gap_m = json.loads(payload('vertical_selection.json'))['release_gap_m']
        vacuum = decode_cdr(payload('stationary_vacuum_response'), VacuumCommandV2.Response)
        require(vacuum.success and vacuum.has_measured_attachment, 'CONTROLLER_SUFFIX_ATTACHMENT')
        self.measured_geometry = geometry_from_message(vacuum.conservative_geometry)
        self.pipeline = PipelineConfiguration(profile.get('operation_pipeline_mode', 'reference'))
        self.prefetched = set(_prefetch_responses(records)) if self.pipeline.prefetch else set()
        self.scenes = ExecutionScenes(folder, records, self.issued, self.model, self.pickup_id, self.release_gap_m)
        self.pairs = {}
        self.pending = None
        self.latest = None
        self.witness = None

    def settled_box(self, geometry):
        return settled_box_from_release(self.model, self.issued, geometry, self.container, self.release_gap_m)

    def request(self, row):
        require(self.pending is None and self.latest is None, 'CONTROLLER_SUFFIX_OVERLAP')
        self.pending = row

    def response(self, folder, row):
        require(self.pending is not None and self.pending['monotonic_ns'] <= row['monotonic_ns'],
                'CONTROLLER_SUFFIX_REQUEST')
        digest = sha256(read_payload(folder, self.pending))
        digest.update(read_payload(folder, row))
        key = digest.hexdigest()
        self.pairs[key] = self.pending, row
        if row['file'] not in self.prefetched:
            self.latest = key
        self.pending = None

    def reuse(self, receipt):
        require(self.pipeline.reuse and self.witness is None and receipt['execution_authorized'] is False
                and receipt['reuse'] in ('call', 'hit', 'coalesced'), 'CONTROLLER_SUFFIX_REUSE')
        self.witness = receipt

    def check(self, folder, verdict, timestamp):
        latest, witness = self.latest, self.witness
        self.latest = self.witness = None
        require(self.pending is None, 'CONTROLLER_SUFFIX_INCOMPLETE')
        if verdict['accepted'] is False and verdict['reason'] == 'CERTIFICATE_OR_SOURCE_NOT_CURRENT':
            require(latest is None and witness is None, 'CONTROLLER_SUFFIX_ORDER')
            return
        key = latest
        if self.pipeline.reuse:
            require(witness and type(witness['next_leg_index']) is int
                    and witness['next_leg_index'] == verdict['index'], 'CONTROLLER_SUFFIX_REUSE')
            key = witness['original_validation_id']
            require(latest == (key if witness['reuse'] == 'call' else None), 'CONTROLLER_SUFFIX_REUSE')
        require(key in self.pairs, 'CONTROLLER_SUFFIX_PAIR')
        if verdict['accepted'] is True:
            require(verdict['reason'] == 'NATIVE_SUFFIX_CHECKED' and verdict['native_validation_id'] == key,
                    'CONTROLLER_SUFFIX_PAIR')
        else:
            require(verdict['reason'] == 'CERTIFICATE_OR_SOURCE_CHANGED_DURING_REVALIDATION'
                    and verdict['native_validation_id'] == '', 'CONTROLLER_SUFFIX_SOURCE')
        first, last = self.pairs[key]
        require(last['monotonic_ns'] <= timestamp, 'CONTROLLER_SUFFIX_TIME')
        request = decode_cdr(read_payload(folder, first), ValidateRouteV2.Request)
        response = decode_cdr(read_payload(folder, last), ValidateRouteV2.Response)
        if witness:
            inputs = geometric_request_key(request, self.model.model_sha256)
            require(witness['input_sha256'] == sha256(inputs).hexdigest(), 'CONTROLLER_SUFFIX_REUSE')
        geometry = self.validate(verdict['index'], request, response)
        self.scenes.suffix(verdict, timestamp, request, first, geometry, latest is None)

    def check_view(self, row, request):
        return self.scenes.view(row, request, self.limits)

    def finish(self):
        require(self.pending is None and self.witness is None and self.latest is None,
                'CONTROLLER_SUFFIX_INCOMPLETE')

    def validate(self, index, request, response):
        plan = self.issued
        velocity, acceleration = self.limits
        require(type(index) is int and 0 <= index < len(self.legs)
                and request.request_id == plan.identity.request_id
                and request.scene_revision == plan.identity.scene_revision
                and request.route_digest == plan.plan_digest
                and re.fullmatch('[0-9a-f]{64}', request.scene_digest)
                and request.max_sample_dt_ns == MAX_CERT_SAMPLE_DT_NS
                and request.max_sample_step_m == .01 and request.distance_stride == 2**30
                and list(request.joint_velocity_limits) == [velocity]*6
                and list(request.joint_acceleration_limits) == [acceleration]*6
                and 0 < request.budget_s < math.inf, 'CONTROLLER_SUFFIX_IDENTITY')
        reason = _valid_response(response, request, self.model.model_sha256)
        require(not reason, 'CONTROLLER_SUFFIX_RESPONSE:' + reason)
        geometry = plan.predicted_attachment if plan.legs[index].phase == 'pick' else self.measured_geometry
        scenes = request.load_state_scenes
        validate_phase_payloads(scenes, pickup_object_id=self.pickup_id, geometry=geometry,
            world_from_pick_box=plan.world_from_pick_box, world_from_settled_box=self.settled_box(geometry))
        for scene in scenes:
            objects = {obj.id for obj in scene.world.collision_objects}
            require({'pickup_platform', 'airport_container_real', 'robot_pedestal'} <= objects,
                    'CONTROLLER_SUFFIX_SCENE')
        expected = self.legs[index:]
        for i, leg in enumerate(expected):
            if leg.edge_id == 'pick_lift':
                expected[i] = deepcopy(leg)
                bind_departure_leg(expected[i], scenes[leg.load_state_index], geometry,
                                   plan.world_from_pick_tool, self.lift, self.pickup_id)
        require(request.legs == expected, 'CONTROLLER_SUFFIX_LEGS')
        return geometry
