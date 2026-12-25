"""CDR collisions, sampling grids and controlled mutations of rehashed journals."""
from copy import deepcopy
from dataclasses import asdict
from hashlib import sha256
import json

import pytest
from moveit_msgs.msg import CollisionObject, PlanningScene
from rclpy.serialization import deserialize_message as decode, serialize_message as encode

from chain_controller import ControllerReplay
from luggage_description.payload_geometry.transport import geometry_to_message
from luggage_msgs.msg import RouteLegResultV2
from luggage_msgs.srv import ValidateRouteV2 as Route, VacuumCommandV2
from luggage_planning.joint_operation.adapters import operation_plan_to_message
from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.contracts import (
    JointKnot, JointOperationPlan, OperationBarrier, OperationIdentity, OperationLeg, OPERATION_JOINTS,
    seal_operation_plan)
from luggage_planning.joint_operation.pickup_departure import bind_departure_leg
from luggage_planning.joint_operation.preparation_profile import DEFAULT_ACCELERATION_SCALE, DEFAULT_VELOCITY_SCALE
from luggage_planning.joint_operation.scenes import PHASES, build_operation_scenes
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from luggage_planning.placement_prior.contracts import Snapshot, Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits


@pytest.fixture
def synthetic_scenes(monkeypatch):
    from unittest.mock import create_autospec
    from chain_scene import ExecutionScenes

    scenes = create_autospec(ExecutionScenes, spec_set=True)
    scenes.return_value.view.return_value = 60.
    monkeypatch.setattr('chain_suffix.ExecutionScenes', scenes)
    return scenes.return_value


def _model(runtime):
    names = ('world', 'j1', 'j2', 'j3', 'j4', 'j5', 'suction_contact_frame')
    links = ''.join(f'<link name="{name}"/>' for name in names)
    joints = ''.join(f'<joint name="{joint}" type="revolute"><parent link="{names[i]}"/>'
                     f'<child link="{names[i+1]}"/><axis xyz="0 0 {(-1)**i}"/></joint>'
                     for i, joint in enumerate(OPERATION_JOINTS))
    urdf, srdf = f'<robot name="test">{links}{joints}</robot>', '<robot name="test"/>'
    (runtime/'robot.urdf').write_text(urdf)
    (runtime/'robot.srdf').write_text(srdf)
    return sha256((urdf+srdf).encode()).hexdigest()


def native_records(runtime, records):
    model = _model(runtime)
    identity = OperationIdentity('trial', 'scene', 'snapshot', 'geometry', model,
                                 7, 'observation', 12, 15, 'box', 1, 'contact')
    names = ('align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat')
    phases = ('pick', 'pick', 'carry', 'carry', 'carry', 'retreat')
    legs = []
    for events, name, phase in zip(records, names, phases, strict=True):
        path = dict(events)['motion_goal'].trajectory.joint_trajectory
        knots = tuple(JointKnot(p.positions, p.velocities, p.accelerations, p.effort, p.time_from_start.sec*10**9)
                      for p in path.points)
        legs.append(OperationLeg(name, phase, 'trial', 'scene', 15, OPERATION_JOINTS, knots))
    geometry = freeze_geometry((.55, .40, .25), (0., 0., .125), (1., 0., 0., 0.),
                               EnvelopeLimits(0., (0., 0., 0.), (0., 0.), 0.))
    grip = Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw)
    zero = Transform((0., 0., 0.), (0., 0., 0., 1.))
    pick = Transform((0., 0., .05), zero.quaternion_xyzw)
    release = zero.compose(grip)
    settled = Transform((0., 0., .115), release.quaternion_xyzw)
    barriers = (OperationBarrier(2, 'attachment_confirmed'), OperationBarrier(5, 'release_confirmed'))
    issued = seal_operation_plan(JointOperationPlan(
        identity, 'candidate', 'c'*64, pick.compose(grip), pick, release, zero, settled, geometry,
        (0.,)*6, tuple(legs), barriers, ''))
    prepare = runtime/'prepare'/'cpp'/sha256(b'trial').hexdigest()
    prepare.mkdir(parents=True)
    (prepare/'input.json').write_text(json.dumps(dict(geometry=dict(world_from_container=asdict(zero)))))
    scene = PlanningScene()
    scene.world.collision_objects = [CollisionObject(id=name) for name in
                                     ('pickup_platform', 'airport_container_real', 'robot_pedestal')]
    baseline = Snapshot('scene', 7, 'geometry', model, zero, b'surface', encode(scene))
    snapshots = build_operation_scenes(baseline, pickup_object_id='pickup_box', geometry=geometry,
        world_from_pick_box=issued.world_from_pick_box, world_from_settled_box=settled)
    scenes = [decode(snapshots.for_phase(phase).scene_cdr, PlanningScene) for phase in PHASES]
    velocity, acceleration = cartesian_joint_limits(
        DEFAULT_VELOCITY_SCALE, DEFAULT_ACCELERATION_SCALE, use_sim_time=True)
    wire = [_wire_leg(leg) for leg in legs]
    bind_departure_leg(wire[2], scenes[1], geometry, pick, zero, 'pickup_box')
    for index, events in enumerate(records):
        key = dict(request_id='trial', route_digest=issued.plan_digest,
                   scene_digest=sha256(json.dumps(snapshots.digests).encode()).hexdigest())
        request = Route.Request(**key, scene_revision='scene', load_state_scenes=scenes, legs=wire[index:],
            max_sample_dt_ns=1e7, max_sample_step_m=.01, distance_stride=2**30, budget_s=1.,
            joint_velocity_limits=[velocity]*6, joint_acceleration_limits=[acceleration]*6)
        results = [RouteLegResultV2(edge_id=l.edge_id, valid=True, n_samples=l.n_samples,
                   first_invalid_sample=l.n_samples, min_distance_m=[.1]*l.n_samples) for l in request.legs]
        response = Route.Response(**key, model_sha256=model, all_valid=True, leg_results=results)
        verdict, admission = events[0][1], events[2][1]
        first, last = encode(request), encode(response)
        events[:0] = [('request', first), ('response', last)]
        admission['plan_digest'] = issued.plan_digest
        admission['native_validation_id'] = verdict['native_validation_id'] = sha256(first+last).hexdigest()
    records[0].insert(0, ('vertical_selection.json', dict(release_gap_m=.01)))
    records[2].insert(0, ('stationary_vacuum_response', VacuumCommandV2.Response(
        success=True, has_measured_attachment=True, conservative_geometry=geometry_to_message(geometry))))
    return operation_plan_to_message(issued, identity, issued.plan_digest)


@pytest.mark.parametrize('fault', [
    'none', 'refused', 'missing', 'reversed', 'wrong_pair', 'index', 'model', 'stale', 'orphan',
    'late_response', 'collision', 'partial', 'scene', 'plan', 'phase', 'goal', 'sample', 'start_time',
    'arm', 'acceleration', 'velocity', 'fake_support', 'wrong_support', 'attached', 'platform',
    'contact', 'clearance', 'response_id', 'steps', 'stride', 'budget', 'manifest',
])
def test_native_suffix_evidence(tmp_path, fault, synthetic_scenes):
    from test_saturation_controller import journal, save

    folder, plan, groups = journal(tmp_path, False)
    events = groups[1]
    request = decode(events[0][1], Route.Request)
    response = decode(events[1][1], Route.Response)
    verdict, admission = events[2][1], events[4][1]
    if fault in ('refused', 'collision'):
        response.all_valid = False
        response.detail = 'COLLISION'
    if fault == 'model':
        response.model_sha256 = '7'*64
    if fault == 'partial':
        response.leg_results.pop()
    if fault == 'contact':
        response.leg_results[0].valid = False
    if fault == 'clearance':
        response.leg_results[-1].min_distance_m[0] = -.1
    if fault == 'response_id':
        response.request_id = 'other'
    if fault == 'index':
        verdict['index'] = 2
    if fault == 'scene':
        request.scene_revision = 'other'
    if fault == 'plan':
        response.route_digest = request.route_digest = '9'*64
    if fault == 'goal':
        request.legs[-1].knots.points[1].positions[0] += .02
    if fault == 'phase':
        request.legs[1].load_state_index = 0
    if fault == 'sample':
        request.legs[0].sample_positions_flat[-1] += .02
    if fault == 'start_time':
        request.legs[1].sample_times_ns[0] = 1.
    if fault == 'arm':
        request.legs[-1].joint_names.reverse()
    if fault == 'velocity':
        request.joint_velocity_limits[0] = .05
    if fault == 'acceleration':
        request.joint_acceleration_limits[-1] = .04
    if fault == 'fake_support':
        request.legs[1].pickup_departure.nominal_dimensions_wdh[0] = .03
    if fault == 'wrong_support':
        request.legs[1].support_payload_id = 'other'
    if fault == 'attached':
        request.load_state_scenes[1].robot_state.attached_collision_objects.clear()
    if fault == 'platform':
        del request.load_state_scenes[2].world.collision_objects[0]
    if fault == 'steps':
        request.max_sample_step_m *= 2
    if fault == 'stride':
        request.distance_stride = 0
    if fault == 'budget':
        request.budget_s = float('nan')
    events[0] = 'request', encode(request)
    events[1] = 'response', encode(response)
    key = sha256(events[0][1]+events[1][1]).hexdigest()
    if fault == 'refused':
        key = sha256(events[0][1]+b'prior').hexdigest()
    if fault == 'wrong_pair':
        key = dict(groups[0])['motion_admission']['native_validation_id']
    verdict['native_validation_id'] = admission['native_validation_id'] = key
    if fault == 'missing':
        del events[:2]
    if fault == 'reversed':
        events[0], events[1] = events[1], events[0]
    if fault == 'stale':
        events[:0] = [('request', events[0][1]), ('response', events[1][1])]
        failed = deepcopy(response)
        failed.all_valid = False
        events[3] = 'response', encode(failed)
    if fault == 'manifest':
        (folder.parents[1]/'robot.srdf').write_text('<robot name="other"/>')
    rows = save(folder, groups)
    if fault == 'orphan':
        from test_newton_clock import record
        rows.append(record(folder, f'{len(rows):05d}_request.gz', events[0][1]))
    if fault == 'late_response':
        row = [r for r in rows if r['file'].endswith('_response.gz') and 'vacuum' not in r['file']][1]
        row['monotonic_ns'] += 1_000_000
    if fault == 'none':
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX|CONTROLLER_INCOMPLETE|carrying phase lacks'):
            ControllerReplay({}).verify(folder, plan, rows)


def native_witness(events, model, index):
    from luggage_planning.joint_operation.native_witness_cache import geometric_request_key

    raw = dict(events)
    request = decode(raw['request'], Route.Request)
    key = geometric_request_key(request, model)
    return dict(reuse='call', next_leg_index=index, execution_authorized=False,
                original_validation_id=sha256(raw['request']+raw['response']).hexdigest(),
                input_sha256=sha256(key).hexdigest())


@pytest.mark.parametrize('mode', ['deduplicated', 'prefetched'])
@pytest.mark.parametrize('fault', ['none', 'digest', 'index', 'authorized', 'pair', 'missing', 'unexpected'])
def test_only_equivalent_cached_suffix_can_authorize_motion(tmp_path, mode, fault, synthetic_scenes):
    from test_saturation_controller import journal, save, with_sources

    folder, plan, groups = journal(tmp_path, False)
    for i, events in enumerate(groups):
        verdict = dict(events)['native_suffix_verdict.json']
        witness = native_witness(events, plan.model_sha256, i)
        first = next(j for j, e in enumerate(events) if e[0] == 'native_suffix_verdict.json')
        if i == (2 if mode == 'deduplicated' else 1):
            if mode == 'deduplicated':
                events[first:first] = [('native_witness_reuse.json', deepcopy(witness)),
                                       ('native_suffix_verdict.json', deepcopy(verdict)),
                                       ('barrier_validation_attempt.json', dict(index=i, attempt=0, accepted=True,
                                            reason='NATIVE_SUFFIX_CHECKED', retryable_source_change=False))]
                first += 3
            else:
                prefetch = events[:first] + [('suffix_prefetch.json', dict(index=i, reuse='call',
                    execution_authorized=False, original_validation_id=witness['original_validation_id']))]
                del events[:first]
                first = 0
            witness['reuse'] = 'hit'
            if fault == 'digest':
                witness['input_sha256'] = '0'*64
            if fault == 'index':
                witness['next_leg_index'] = 4
            if fault == 'authorized':
                witness['execution_authorized'] = True
            if fault == 'pair':
                witness['original_validation_id'] = '1'*64
            if fault == 'missing':
                continue
        events.insert(first, ('native_witness_reuse.json', witness))
    groups = [with_sources(events) for events in groups]
    if mode == 'prefetched':
        groups[1][:0] = prefetch
    rows = save(folder, groups, sources=False)
    replay = ControllerReplay(dict(operation_pipeline_mode='reference' if fault == 'unexpected' else mode))
    if fault == 'none':
        replay.verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX_REUSE'):
            replay.verify(folder, plan, rows)
