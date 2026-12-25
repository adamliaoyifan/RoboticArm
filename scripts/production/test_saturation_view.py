import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject

from chain_controller import _expected_view
from chain_records import decode_cdr, read_payload
from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.srv import ValidateRouteV2
from test_newton_clock import record
from test_saturation_controller import movement


def check(plan, request, response, admission, *, bounded=False):
    key = admission['route_digest'], admission['scene_digest']
    return _expected_view(plan, {key: (request, response)}, admission, bounded=bounded)


@pytest.fixture
def view():
    path, events = movement(6, view=True)
    request, response, goal, admission = (value for _, value in events[:4])
    plan = SimpleNamespace(model_sha256=response.model_sha256, scene_revision='scene', request_id='trial')
    assert goal.trajectory.joint_trajectory == path
    return plan, request, response, admission


def test_empty_view_samples_match_issued_controller_knots(view):
    assert check(*view) == view[1].legs[0].knots


@pytest.mark.parametrize('fault', ['response', 'issued_id', 'trajectory', 'stamp', 'bool', 'absent', 'all_legacy'])
def test_uncapped_admission_identifies_the_selected_route_and_response(view, fault):
    from luggage_planning.joint_operation.motion import view_response_digest

    _, request, response, admission = view
    if fault == 'response':
        response.service_time_ns += 1
    elif fault == 'issued_id':
        admission['native_validation_id'] = '0'*64
    elif fault == 'trajectory':
        request.route_digest = response.route_digest = admission['route_digest'] = '1'*64
        admission['native_validation_id'] = view_response_digest(response)
    elif fault == 'stamp':
        admission['robot_state_stamp_ns'] += 1
    elif fault == 'bool':
        admission['robot_state_stamp_ns'] = True
    else:
        del admission['robot_state_stamp_ns']
        if fault == 'all_legacy':
            admission['native_validation_id'] = 'c'*64
    with pytest.raises(ValueError, match='CONTROLLER_VIEW_(RESPONSE_DIGEST|ROUTE)'):
        check(*view)


@pytest.mark.parametrize('target,field,value', [
    ('leg', 'sample_positions_flat', []),
    ('leg', 'sample_times_ns', []),
    ('leg', 'edge_class', 'ALIGN'),
    ('leg', 'support_payload_id', 'foreign'),
    ('leg', 'tcp_link', 'foreign'),
    ('leg', 'spatial_check_link', 'foreign'),
    ('departure', 'support_object_id', 'pickup_platform'),
    ('point', 'effort', [1.]*6),
    ('point', 'velocities', []),
    ('header', 'frame_id', 'foreign'),
    ('duration', 'sec', 2**30),
    ('request', 'joint_velocity_limits', [.1]*6),
    ('request', 'joint_acceleration_limits', [.1]*6),
    ('request', 'max_sample_dt_ns', 2e7),
    ('request', 'max_sample_step_m', .02),
    ('request', 'distance_stride', 0),
    ('request', 'budget_s', 31.),
    ('request', 'scene_revision', 'foreign'),
    ('scene', 'is_diff', True),
    ('robot', 'is_diff', True),
    ('robot', 'attached_collision_objects', [AttachedCollisionObject()]),
    ('response', 'detail', 'refused'),
    ('result', 'detail', 'collision'),
    ('result', 'distance_queries', 0),
    ('result', 'leg_time_ns', 5.),
    ('result', 'distance_time_ns', float('inf')),
])
def test_view_requires_complete_unloaded_native_evidence(view, target, field, value):
    plan, request, response, admission = view
    leg, = request.legs
    scene, = request.load_state_scenes
    point = leg.knots.points[-1]
    elements = dict(leg=leg, departure=leg.pickup_departure, point=point, header=leg.knots.header,
                    duration=point.time_from_start, request=request, scene=scene, robot=scene.robot_state,
                    response=response, result=response.leg_results[0])
    setattr(elements[target], field, value)
    with pytest.raises(ValueError, match='CONTROLLER_VIEW'):
        check(plan, request, response, admission)


@pytest.mark.parametrize('fault', ['sample', 'time', 'joint_names', 'distance', 'short_grid'])
def test_matching_sample_counts_do_not_authorize_a_different_grid(view, fault):
    _, request, response, _ = view
    leg, = request.legs
    result, = response.leg_results
    if fault == 'sample':
        leg.sample_positions_flat[6] += .01
    elif fault == 'time':
        leg.sample_times_ns[1] += 1
    elif fault == 'joint_names':
        leg.joint_names.reverse()
    elif fault == 'distance':
        result.min_distance_m[1] = .1
    else:
        leg.n_samples -= 1
        del leg.sample_times_ns[-1]
        del leg.sample_positions_flat[-6:]
        result.n_samples = result.first_invalid_sample = leg.n_samples
        del result.min_distance_m[-1]
    with pytest.raises(ValueError, match='CONTROLLER_VIEW'):
        check(*view)


@pytest.mark.parametrize('field', ['request_id', 'scene_digest', 'route_digest', 'native_validation_id'])
def test_view_certificate_must_match_admission_and_plan(view, field):
    _, request, response, admission = view
    if field == 'request_id':
        response.request_id = request.request_id = 'other:explore:view'
    else:
        admission[field] = 'invalid' if field == 'native_validation_id' else '0'*64
    with pytest.raises(ValueError, match='CONTROLLER_VIEW'):
        check(*view)


def test_archived_view_rejects_empty_arrays_with_original_native_count(tmp_path):
    folder = (Path(__file__).resolve().parents[2]/'docs/status/evidence/sim-mainline'
              /'closure_w2_10r.20261224_5feb1513/R01/world/operation/execution/8716403001145414_5e7698050dcb3b81')
    if not folder.is_dir():
        pytest.skip('R01 execution journal unavailable')
    records = json.loads((folder/'manifest.json').read_bytes())['records']

    def raw(index):
        return read_payload(folder, records[index])

    plan = decode_cdr(raw(0), ExecuteJointOperationV2.Goal).plan
    request = decode_cdr(raw(1057), ValidateRouteV2.Request)
    response = decode_cdr(raw(1058), ValidateRouteV2.Response)
    goal = decode_cdr(raw(1116), ExecuteTrajectory.Goal)
    admission = json.loads(raw(1117))
    assert check(plan, request, response, admission, bounded=True) == goal.trajectory.joint_trajectory
    leg, = request.legs
    assert leg.n_samples == 1877
    leg.sample_positions_flat = []
    leg.sample_times_ns = []
    changed = record(tmp_path, records[1057]['file'], request)
    request = decode_cdr(read_payload(tmp_path, changed), ValidateRouteV2.Request)
    with pytest.raises(ValueError, match='CONTROLLER_VIEW'):
        check(plan, request, response, admission, bounded=True)
