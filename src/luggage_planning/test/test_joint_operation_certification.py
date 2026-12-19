"""Reject incomplete native receipts and preserve controller interpolation."""
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from luggage_msgs.msg import RouteLegV2

from luggage_planning.joint_operation.certification import _valid_response, _wire_leg, EndpointModel
from luggage_planning.joint_operation.planner import timed_operation_leg
from test_joint_operation_contracts import example_plan
from test_snapshot_joint_path_native import robot_fixture


def fixture():
    request=NS(request_id='req',route_digest='route',scene_digest='scene',
               joint_velocity_limits=[.314]*6, joint_acceleration_limits=[.314]*6,
               legs=[RouteLegV2(edge_id='carry',n_samples=3)])
    response=NS(request_id='req',route_digest='route',scene_digest='scene',model_sha256='model',
        result=0,all_valid=True,detail='',leg_results=[NS(edge_id='carry',valid=True,reason='',
            n_samples=3,first_invalid_sample=3,min_distance_m=[.1,float('nan'),float('nan')],
            contacts=[],support_contacts=[])])
    return request,response


def test_native_receipt_requires_explicit_all_samples_and_identity():
    request,response=fixture()
    assert _valid_response(response,request,'model')==''


@pytest.mark.parametrize('field,value', [('request_id','stale'),('route_digest','stale'),
    ('scene_digest','stale'),('model_sha256','stale'),('result',3),('all_valid',False),('leg_results',[])])
def test_foreign_or_incomplete_native_response_refuses(field,value):
    request,response=fixture()
    setattr(response,field,value)
    assert _valid_response(response,request,'model')


@pytest.mark.parametrize('field,value', [('edge_id','other'),('valid',False),('reason','COLLISION'),
    ('n_samples',2),('first_invalid_sample',2),('min_distance_m',[.1]),
    ('min_distance_m',[float('nan')]*3),('min_distance_m',[.1,-.001001,float('nan')]),
    ('min_distance_m',[.1,-.01,float('nan')]),('contacts',[object()]),('support_contacts',[object()])])
def test_per_leg_missing_samples_contacts_and_bad_clearance_refuse(field,value):
    request,response=fixture()
    setattr(response.leg_results[0],field,value)
    assert _valid_response(response,request,'model')


def test_wire_uses_controller_quintic_samples_and_original_unmodified_knots():
    from luggage_planning.motion.moveit_state_validity import sample_states,sample_grid
    from luggage_planning.joint_operation.certification import _trajectory
    source=timed_operation_leg('carry','carry',((0.,)*6,(.005,)*6,(.01,)*6),
        example_plan().identity,.2,.1)
    original=deepcopy(source)
    message=_wire_leg(source)
    assert source==original
    assert message.n_samples>len(source.knots)
    assert tuple(p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in message.knots.points)==tuple(k.time_from_start_ns for k in source.knots)
    times,states=sample_grid(_trajectory(source)),sample_states(_trajectory(source))
    unique=[]
    for t,row in zip(times,states):
        if not unique or t>unique[-1][0]: unique.append((t,row))
    assert list(message.sample_times_ns)==[t for t,_ in unique]
    assert tuple(message.sample_positions_flat)==tuple(v for _,row in unique for v in row)


def test_fk_model_keeps_world_base_transform_and_refuses_unsupported_joint_type():
    from luggage_planning.placement_prior.contracts import Transform
    xml,srdf=robot_fixture()
    shifted=xml.replace('<child link="base"/>','<child link="base"/><origin xyz="1 2 3"/>',1)
    model=EndpointModel(shifted,srdf,position_tolerance_m=.002,orientation_tolerance_rad=.02)
    assert model.matches((0.,)*6,Transform((2.2,2.,3.),(0.,0.,0.,1.)))
    assert not model.matches((0.,)*6,Transform((1.2,0.,0.),(0.,0.,0.,1.)))
    with pytest.raises(ValueError,match='six-revolute'):
        EndpointModel(xml.replace('type="revolute"','type="continuous"',1),srdf,
            position_tolerance_m=.002,orientation_tolerance_rad=.02)


@pytest.mark.parametrize('query_budget_s', [None, .2])
def test_caller_cancellation_records_unique_rpc_without_native_response(query_budget_s):
    import json
    import time
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import ValidateRouteV2
    from luggage_planning.joint_operation.certification import NativeOperationCertificationPort
    from test_joint_operation_certification_native import operation
    xml, srdf = robot_fixture()
    model = EndpointModel(xml, srdf, position_tolerance_m=.002, orientation_tolerance_rad=.02)
    stopped = [False]
    class Future:
        def done(self): return True  # Native has finished by the next invocation.
        def add_done_callback(self, callback): pass  # Caller has no response notification.
    class Client:
        def service_is_ready(self): return True
        def call_async(self, request):
            stopped[0] = True
            return Future()
    rows = []
    port = NativeOperationCertificationPort(NS(create_client=lambda *args: Client()), model,
        velocity_limits=(.314,)*6, acceleration_limits=(.314,)*6, release_drop_m=.05,
        recorder=lambda kind,raw:rows.append((kind,raw)))
    draft,candidate = operation(model)
    for _ in range(2):
        stopped[0] = False
        outcome = port.certify(draft,candidate,deadline=time.monotonic()+5.,
            cancelled=lambda:stopped[0],query_budget_s=query_budget_s)
        assert not outcome.passed and outcome.reason == 'CANCELLED_OR_DEADLINE'
    assert [kind for kind,_ in rows] == ['request','terminal','request','terminal']
    requests = [deserialize_message(raw, ValidateRouteV2.Request) for kind,raw in rows if kind=='request']
    terminals = [json.loads(raw) for kind,raw in rows if kind=='terminal']
    assert requests[0].request_id != requests[1].request_id
    assert all(0 < request.budget_s <= 5. for request in requests)
    if query_budget_s is not None:
        assert all(request.budget_s == query_budget_s for request in requests)
    for request,terminal in zip(requests,terminals):
        assert terminal['request_id'] == request.request_id
        assert terminal['response_received'] is False
        assert terminal['reason'] == 'CANCELLED_OR_DEADLINE'
        assert terminal['end_monotonic_ns'] >= terminal['start_monotonic_ns']
    assert outcome.identity == draft.identity


@pytest.mark.parametrize('interval_ns,count', [(10_000_000, 17000), (12_323_450, 17000),
                                                (20_000_000, 3), (20_000_001, 3)])
def test_resource_estimate_counts_actual_native_samples_not_shared_endpoints(interval_ns, count):
    from dataclasses import replace
    from luggage_planning.joint_operation.certification import _wire_sample_count
    source = timed_operation_leg('carry', 'carry', ((0.,)*6, (.01,)*6),
                                 example_plan().identity, .2, .1)
    knot = source.knots[0]
    dense = replace(source, knots=tuple(replace(knot, time_from_start_ns=i*interval_ns)
                                       for i in range(count)))
    wire = _wire_leg(dense)
    assert _wire_sample_count(dense) == wire.n_samples
    assert len(wire.sample_times_ns) == len(set(wire.sample_times_ns))
    assert set(k.time_from_start_ns for k in dense.knots) <= set(wire.sample_times_ns)
    assert max(b-a for a,b in zip(wire.sample_times_ns, wire.sample_times_ns[1:])) <= 10_000_000
    if count == 17000 and interval_ns > 10_000_000:
        assert 3*(count-1) > 50000  # old preflight rejected this valid bounded grid
        assert wire.n_samples < 50000

@pytest.mark.parametrize('distance', [0., -.0005, -.001])
def test_shared_contact_tolerance_accepts_native_valid_shallow_contact(distance):
    request,response=fixture()
    response.leg_results[0].min_distance_m=[distance,float('nan'),float('nan')]
    assert _valid_response(response,request,'model') == ''
