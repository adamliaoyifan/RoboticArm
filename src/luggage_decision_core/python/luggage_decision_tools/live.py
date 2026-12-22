"""Measured simulation drafts. The Prepare owner retains certification and issuance."""
from dataclasses import asdict, replace
from pathlib import Path
import math
import os
import time

import numpy as np
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message
from luggage_description.operation_ratios import MIN_SUPPORT_RATIO
from luggage_packing.continuous_support import CONTINUOUS, support_candidate_id, support_settings
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.payload_geometry.payload_envelope import departure_fields
from luggage_msgs.msg import DirectedSuctionQueryV2
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.adapters import operation_plan_to_message
from luggage_planning.joint_operation.candidates import CandidateBindingContext
from luggage_planning.joint_operation.candidate_geometry import materialize_candidate
from luggage_planning.joint_operation.contact_binding import derive_contact_geometry
from luggage_planning.joint_operation.contracts import (
    JointKnot, JointOperationPlan, OperationBarrier, OperationIdentity, OperationLeg,
    OPERATION_JOINTS, seal_operation_plan,
)
from luggage_planning.joint_operation.planner import certificate_matches
from luggage_planning.joint_operation.preparation_profile import CPP_PREPARE_LIMIT_S
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform

from .core_client import CoreClient
from .evidence import atomic_bytes, atomic_json, sha256
from .input_geometry import checked_inset, domain_bearing_direction, observed_geometry


LEG_NAMES = ('align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat')
LOAD_STATES = (0, 0, 1, 1, 1, 2)


def checked_route(raw, result, identity, scene_sha, *, motion=None):
    if sha256(raw) != result['draft_sha256']:
        raise ValueError('CPP_ROUTE_DIGEST')
    key = f'{identity.model_sha256}:{identity.observation_id}:{scene_sha}'
    expected = sha256(key.encode())
    if motion is not None and result.get('draft_motion_sha256') != sha256(raw + motion):
        raise ValueError('CPP_MOTION_DIGEST')
    route = deserialize_message(raw if motion is None else motion, ValidateRouteV2.Request)
    # The route starts in the pick phase, a private diff of the base scene.
    phases = result['phase_identities']
    if (result['scene_identity'] != expected or len(phases) != 3 or len(set(phases)) != 3
            or len(route.load_state_scenes) != (3 if motion is None else 0) or route.scene_revision != phases[0]
            or route.scene_digest != sha256(''.join(phases).encode())):
        raise ValueError('CPP_ROUTE_SCENE')
    return route_legs(route, identity)


def route_legs(route, identity):
    if route.request_id != identity.request_id or len(route.legs) != 6:
        raise ValueError('CPP_ROUTE_IDENTITY')
    legs = []
    for leg, name, state in zip(route.legs, LEG_NAMES, LOAD_STATES):
        if (leg.edge_id != name or leg.load_state_index != state or leg.carrying != (state == 1)
                or tuple(leg.joint_names) != OPERATION_JOINTS
                or tuple(leg.knots.joint_names) != OPERATION_JOINTS):
            raise ValueError('CPP_LEG_IDENTITY')
        knots = tuple(JointKnot(p.positions, p.velocities, p.accelerations, p.effort,
                                p.time_from_start.sec * 10**9 + p.time_from_start.nanosec)
                      for p in leg.knots.points)
        legs.append(OperationLeg(name, ('pick', 'carry', 'retreat')[state], identity.request_id,
                                 identity.scene_revision, identity.robot_state_stamp_ns,
                                 OPERATION_JOINTS, knots))
    return tuple(legs)


def same_pose(left, right):
    return (np.allclose(left.translation, right.translation, atol=1e-8, rtol=0)
            and abs(np.dot(left.quaternion_xyzw, right.quaternion_xyzw)) >= 1 - 1e-10)


def policy_fields(policy):
    if policy is None:
        return {}
    vertical = policy.as_dict()['vertical']
    for profile in vertical['profiles']:
        profile.pop('name')
    return dict(vertical_policy=vertical, policy_digest=policy.digest,
                tool_arm_planning_margin_m=policy.collision.tool_arm_planning_margin_m)


def selected_vertical(policy, result):
    from luggage_planning.joint_operation.vertical_selection import VerticalSelection
    selected = result['selected']
    if policy is None:
        if 'chosen_vertical' in selected or 'policy_digest' in result:
            raise ValueError('UNEXPECTED_VERTICAL_POLICY')
        return None
    value = VerticalSelection(policy_digest=result['policy_digest'], **selected['chosen_vertical'])
    value.validate(policy)
    if value.release_gap_m not in selected['placement']['admissible_gaps_m']:
        raise ValueError('CPP_RELEASE_GAP_MISMATCH')
    return value


def check_support_parity(placement, verdict):
    interval = placement.get('predicted_settlement_interval_m')
    if (verdict['layer_id'] != placement['layer_id']
            or not math.isclose(verdict['support_ratio'], placement['support_ratio'], rel_tol=0., abs_tol=1e-9)
            or not isinstance(interval, list) or len(interval) != 2
            or not all(type(v) in (float, int) and math.isfinite(v) for v in interval)
            or not 0 <= interval[0] <= interval[1]
            or not np.allclose(interval, verdict['predicted_settlement_interval_m'], rtol=0., atol=1e-9)):
        raise ValueError('CPP_SUPPORT_PARITY')


def check_binding(bound, selected):
    local = bound.world_from_pick_box.inverse().compose(bound.world_from_pick_tool)
    # Only the legacy wire format names the settled reference "release".
    reference = 'world_from_release_tool'
    if 'chosen_vertical' in selected:
        reference = 'world_from_settled_tool'
        release_tool = getattr(bound, 'world_from_release_tool', None) or bound.world_from_place_tool
        if not same_pose(release_tool, Transform(**selected['world_from_release_tool'])):
            raise ValueError('CPP_RELEASE_MISMATCH')
    if (not same_pose(bound.world_from_pick_tool, Transform(**selected['world_from_pick_tool']))
            or not same_pose(local, Transform(**selected['box_from_tool']))
            or not same_pose(bound.world_from_settled_box.compose(local),
                             Transform(**selected[reference]))):
        raise ValueError('CPP_CONTACT_MISMATCH')


def measured_world(config, request, snapshot, measured, *, min_support_ratio=MIN_SUPPORT_RATIO,
                   eval_placement_inset_m=0., support_model=None, **support):
    source = measured.source
    if (source.producer != 'observer' or source.scene_revision != snapshot.scene_revision or str(source.epoch) != request.expected_map_epoch
            or source.geometry_hash != snapshot.geometry_hash or source.geometry_hash != request.geometry_hash
            or source.geometry_hash != descriptor_from_scene_config(config).geometry_hash
            or source.map_revision != snapshot.map_revision or source.map_revision != request.expected_map_revision
            or snapshot.model_hash != request.expected_model_sha256
            or snapshot.surface_content_hash != sha256(measured.surface.record_json)):
        raise ValueError('CPP_WORLD_IDENTITY_MISMATCH')
    geometry, opening = observed_geometry(config, measured, snapshot.scene_cdr,
                                          min_support_ratio=min_support_ratio,
                                          eval_placement_inset_m=eval_placement_inset_m,
                                          support_model=support_model, **support)
    if not same_pose(snapshot.world_from_container, Transform(**geometry['world_from_container'])):
        raise ValueError('CPP_CONTAINER_POSE_MISMATCH')
    return geometry, opening


def process_identity(pid):
    return dict(pid=pid, executable=str(Path(f'/proc/{pid}/exe').resolve(strict=True)))


class MeasuredDecision:
    def __init__(self, root, config, xml, semantic, preparation, *, policy,
                 min_support_ratio=MIN_SUPPORT_RATIO, ratios_digest='', eval_placement_inset_m=0.,
                 support_policy=None, support_thresholds=None):
        if policy is None:
            raise ValueError('CPP_ADAPTIVE_VERTICAL_POLICY_REQUIRED')
        self.min_support_ratio = min_support_ratio
        self.support_settings = support_settings(support_policy, support_thresholds)
        self.ratios_digest = ratios_digest
        self.eval_placement_inset_m = checked_inset(eval_placement_inset_m)
        self.policy = policy
        self.root, self.config, self.owner = root, config, preparation
        root.mkdir()
        urdf, srdf = root/'robot.urdf', root/'robot.srdf'
        atomic_bytes(urdf, xml.encode())
        atomic_bytes(srdf, semantic.encode())
        prefix = Path(get_package_prefix('luggage_decision_core')).parent
        self.core = CoreClient(prefix, root/'process', urdf=urdf, srdf=srdf,
                               snapshot_process=process_identity).__enter__()
        if self.core.ready['model_sha256'] != sha256((xml+semantic).encode()):
            self.close()
            raise ValueError('CPP_ROBOT_MODEL_MISMATCH')

    def close(self):
        if self.core is not None:
            self.core.__exit__(None, None, None)
            self.core = None

    def contacts(self, request, inputs, limit, bearing_direction=None):
        domain = inputs.domain
        sample = dict(cell_size_m=domain.cell_size_m, shape=domain.shape,
                      origin_uv_top_m=domain.origin_uv_top_m)
        result = self.core.call(dict(operation='contact_proposals', domain=sample), deadline=limit)
        queries = [DirectedSuctionQueryV2(**q) for q in result['queries']]
        accepted = {}
        for i in range(0, len(queries), 8):
            evidence = self.owner.contacts.evaluate(
                domain, request.detection, queries[i:i+8], self.owner.model, deadline=limit,
                cancelled=lambda: False, retained_observation=inputs.retained_observation)
            if not evidence.complete:
                raise ValueError(evidence.reason)
            for contact in evidence.contacts:
                accepted[contact.quality.evidence_sha256] = contact
        if not accepted:
            raise ValueError('CPP_NO_MEASURED_CONTACT')
        rows = []
        for key, contact in accepted.items():
            fitted = derive_contact_geometry(domain, contact, self.owner.limits, request.observation_id, 0, None)
            offset = fitted.grasp.box_from_tcp
            conservative = fitted.geometry.conservative
            collision = Transform(conservative.t_tcp_box_translation, conservative.t_tcp_box_quaternion_xyzw)
            rows.append(dict(observation_id=key, offset_box_m=offset.translation, box_from_tool=asdict(offset),
                             collision_dimensions_wdh=conservative.dimensions_wdh,
                             tool_from_collision_box=asdict(collision),
                             **departure_fields(conservative)))
        box = dict(id=domain.instance_id, pickup_object_id=inputs.pickup_object_id,
                   dimensions_wdh=domain.box_wdh, contacts=rows,
                   world_from_pick_box=asdict(fitted.pick_box))
        if os.environ.get("ELFIN_SIM_PICKUP_TRUTH") == "1" and domain.box_id == domain.instance_id:
            box["guarded_pickup_departure"] = True
        if bearing_direction is not None:
            box['bearing_direction'] = bearing_direction
        return box, accepted

    def prepare(self, request, response, inputs, measured, started, deadline, finalize, trace):
        response.success = False
        deadline = min(deadline, started + CPP_PREPARE_LIMIT_S)
        domain, snapshot = inputs.domain, inputs.snapshot
        if (not request.robot_state_stamp_valid or inputs.retained_observation is None
                or domain.generation != request.generation or not math.isfinite(deadline)):
            raise ValueError('CPP_OBSERVATION_REQUIRED')
        identity = OperationIdentity(request.request_id, snapshot.scene_revision,
            sha256(repr(snapshot.identity).encode()), snapshot.geometry_hash, snapshot.model_hash,
            snapshot.map_revision, request.observation_id, domain.stamp_ns, int(request.robot_state_stamp_ns),
            domain.box_id, domain.generation, domain.contact_model_hash)
        binding = CandidateBindingContext(snapshot, domain, self.owner.limits,
                                          inputs.pickup_object_id, request.observation_id)
        folder = self.root/sha256(request.request_id.encode())
        folder.mkdir()
        bearing_direction = domain_bearing_direction(
            tuple(float(v) for v in domain.normal_world), tuple(float(v) for v in domain.box_quaternion_xyzw),
            tuple(float(v) for v in domain.box_wdh), max(domain.shape) * domain.cell_size_m)
        admission = inputs.placement_admission
        if admission.min_support_ratio != self.min_support_ratio:
            raise ValueError('SUPPORT_RATIO_MISMATCH')
        admission.pin_support(**self.support_settings, bearing_direction=bearing_direction,
                              bearing_policy='prepare',
                              max_combined_release_drop_m=self.policy.vertical.max_combined_release_drop_m)
        atomic_json(folder/'identity.json', dict(operation=asdict(identity), source=asdict(measured.source),
            operation_ratios_sha256=self.ratios_digest, support=admission.support_params,
            bearing_policy=admission.bearing_policy))
        geometry, opening = measured_world(self.config, request, snapshot, measured,
                                           min_support_ratio=self.min_support_ratio,
                                           eval_placement_inset_m=self.eval_placement_inset_m,
                                           support_model=admission.support_model,
                                           bearing_policy=admission.bearing_policy, **self.support_settings)
        if geometry['placed']:
            trace.append(('directed_support_patches', sum('measured_direction' in patch
                                                          for patch in geometry['supports'])))
        contact_limit = deadline - self.core.ready['certification_reserve_s'] - self.core.ready['response_reserve_s']
        box, contacts = self.contacts(request, inputs, contact_limit,
                                      bearing_direction=bearing_direction)
        scene, route = folder/'scene.cdr', folder/'draft.cdr'
        atomic_bytes(scene, snapshot.scene_cdr)
        certifier = self.owner.planner.certification
        # The core uses one conservative bound for all six axes.
        timing = dict(velocity=min(certifier.velocity_limits),
                      acceleration=min(certifier.acceleration_limits))
        payload = dict(timing_limits=timing, operation='decide', request_start_steady_s=started, request_id=request.request_id,
                       scene_cdr_path=str(scene), scene_sha256=sha256(snapshot.scene_cdr),
                       model_sha256=snapshot.model_hash, observation_identity=request.observation_id,
                       geometry=geometry, opening=opening, boxes=[box], start=list(map(float, request.start_joints)),
                       candidate_limit=request.candidate_limit,
                       require_opening_knot=True, draft_path=str(route), motion_path=str(folder/'motion.cdr'))
        payload.update(policy_fields(self.policy))
        atomic_json(folder/'input.json', payload)
        result = self.core.call(payload, deadline=deadline)
        atomic_json(folder/'result.json', result)
        trace.append(('cpp_decision', request.request_id, measured.source.content_sha256,
                      len(contacts), result.get('reason'), result.get('draft_sha256')))
        if result.get('complete') is not True:
            response.reason = 'CPP_DECISION_REFUSED:' + result.get('reason', 'NO_DRAFT')
            return
        raw = route.read_bytes()
        legs = checked_route(raw, result, identity, payload['scene_sha256'],
                             motion=(folder/'motion.cdr').read_bytes())
        vertical = selected_vertical(self.policy, result)
        selected = result['selected']
        placement = selected['placement']
        authorities = placement['support_authority'].removesuffix(';').split(';')
        if (placement['box_id'] != domain.instance_id or set(authorities) != {geometry['identity']}
                or selected['contact_sha256'] not in contacts):
            raise ValueError('CPP_SELECTION_IDENTITY')
        if admission.support_model is not None and (
                placement.get('support_policy') != CONTINUOUS
                or placement.get('elevation_evidence_digest') != admission.support_model.digest):
            raise ValueError('CPP_SUPPORT_IDENTITY')
        contact = contacts[selected['contact_sha256']]
        target = PlacementCandidate('cpp-'+result['draft_sha256'][:16], Transform(**placement['container_from_box']))
        bound = binding.bind(contact, target, rank=0, pick_clearances={'pre_grasp': .25}, vertical=vertical)
        if vertical is not None:
            vertical.check_release(snapshot.world_from_container, bound.world_from_settled_box,
                                   bound.world_from_release_box)
            if (not same_pose(bound.place_entry, Transform(**selected['place_entry']))
                    or not same_pose(bound.place_retreat, Transform(**selected['place_retreat']))):
                raise ValueError('CPP_VERTICAL_WAYPOINT_MISMATCH')
            inputs = replace(inputs, vertical=vertical,
                placement_admission=inputs.placement_admission.for_release(vertical.release_gap_m))
            trace.append(('chosen_vertical', asdict(vertical)))
        bound = replace(bound, candidate_id=support_candidate_id(bound.candidate_id, admission.support_params))
        check_binding(bound, selected)
        verdict = inputs.placement_admission(bound)
        trace.append(('bound_placement_admission', bound.candidate_id, verdict))
        if admission.support_model is not None and verdict['accepted']:
            check_support_parity(placement, verdict)
        if not verdict['accepted']:
            raise ValueError('CPP_PLACEMENT_REFUSED:'+verdict['reason'])
        bound = replace(bound, place_entry=Transform(**selected['place_entry']),
                        place_retreat=Transform(**selected['place_retreat']))
        candidate = materialize_candidate(snapshot, bound, pickup_object_id=inputs.pickup_object_id)
        draft = seal_operation_plan(JointOperationPlan(
            identity, candidate.candidate_id, 'pending-native-certification',
            candidate.world_from_pick_box, candidate.world_from_pick_tool,
            candidate.world_from_release_box, candidate.world_from_release_tool,
            candidate.world_from_settled_box, candidate.predicted_attachment,
            tuple(map(float, request.start_joints)), legs,
            (OperationBarrier(2, 'attachment_confirmed'), OperationBarrier(5, 'release_confirmed')), ''))
        receipt = certifier.certify(draft, candidate, deadline=deadline, cancelled=lambda: False,
                                    vertical=vertical)
        if not certificate_matches(receipt, draft, candidate):
            raise ValueError('CPP_CERTIFICATION_REFUSED:'+receipt.reason)
        plan = seal_operation_plan(replace(draft, certificate_id=receipt.certificate_id, plan_digest=''))
        final = finalize(plan, candidate, inputs, deadline)
        trace.extend(final.trace)
        if final.plan is None:
            response.reason = final.reason
            return
        message = operation_plan_to_message(final.plan, final.plan.identity, final.plan.plan_digest)
        if time.monotonic() >= deadline:
            raise TimeoutError('CPP_PREPARE_DEADLINE')
        response.plan, response.success, response.reason = message, True, 'PLAN_READY'
        return vertical
