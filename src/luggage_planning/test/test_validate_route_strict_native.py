"""Installed MoveIt validation service, isolated synthetic six-axis model."""
import math
import os
import threading

import pytest
from luggage_msgs.srv import ValidateRouteV2
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message, deserialize_message

from luggage_planning.joint_operation.certification import _valid_response, _wire_leg
from luggage_planning.joint_operation.geometric_check import geometric_check_response
from luggage_planning.motion.trajectory_timing import hardware_joint_limits
from test_joint_operation_certification_native import native_gate, operation

pytestmark = pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_CERTIFIER_EXECUTABLE'),
                                reason='requires installed native service')


@pytest.fixture
def route(native_gate):
    draft, candidate = operation(native_gate.model)
    leg = _wire_leg(draft.legs[0])
    leg.edge_class = 'GEOMETRIC_PROPOSAL'
    velocity, acceleration = hardware_joint_limits()
    return ValidateRouteV2.Request(request_id='strict', route_digest='r', scene_digest='s',
        load_state_scenes=[deserialize_message(candidate.scenes.pick.scene_cdr, PlanningScene)],
        joint_velocity_limits=[velocity]*6, joint_acceleration_limits=[acceleration]*6,
        max_sample_dt_ns=1e7, distance_stride=100000, legs=[leg])


def call(gate, request, geometric=False):
    client = (gate.node.create_client(ValidateRouteV2, '/validate_geometric_route_v2')
              if geometric else gate.port.client)
    assert client.wait_for_service(timeout_sec=5.)
    gate.port.recorder('request', serialize_message(request))
    future = client.call_async(request)
    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    assert ready.wait(5.)
    response = future.result()
    gate.port.recorder('response', serialize_message(response))
    return response


@pytest.mark.parametrize('field', ['joint_velocity_limits', 'joint_acceleration_limits'])
@pytest.mark.parametrize('bad', [[], [.1]*5, [.1]*7, [0.]*6, [.1]*5+[-.1], [.1]*5+[math.nan],
                                  [.1]*5+[math.inf], [1.e30]*6, 'above'])
def test_shape_and_s20_caps_precede_scene_load(native_gate, route, field, bad):
    if bad == 'above':
        bad = [math.nextafter(getattr(route, field)[0], math.inf)]*6
    setattr(route, field, bad)
    response = call(native_gate, route)
    assert response.result == 1 and not response.all_valid and not response.leg_results
    assert 'limits' in response.detail


def test_geometric_receipt_has_no_execution_authority(native_gate, route):
    valid = call(native_gate, route)
    assert not _valid_response(valid, route, native_gate.model.model_sha256)
    route.joint_velocity_limits = route.joint_acceleration_limits = [0.]*6
    assert call(native_gate, route).result == 1
    geometric = call(native_gate, route, geometric=True)
    assert geometric_check_response(geometric, route, native_gate.model.model_sha256).valid
    assert _valid_response(geometric, route, native_gate.model.model_sha256) == 'GEOMETRIC_RECEIPT_NOT_EXECUTABLE'


def test_extremum_between_legal_knots(native_gate, route):
    leg = route.legs[0]
    for knot in leg.knots.points:
        knot.velocities = knot.accelerations = [0.]*6
    route.joint_velocity_limits = [.001]*6
    result = call(native_gate, route)
    assert result.result == 0 and not result.all_valid
    assert result.leg_results[0].reason == 'VELOCITY_LIMIT'
    assert 'continuous interval' in result.leg_results[0].detail


@pytest.mark.parametrize('native_gate', [True], indirect=True, scope='module')
def test_sim_clock_preserves_simulation_envelope_but_requires_both_rows(native_gate, route):
    route.joint_velocity_limits = [.3]*6
    route.joint_acceleration_limits = [.5]*6
    assert call(native_gate, route).all_valid
    route.joint_acceleration_limits = []
    assert call(native_gate, route).result == 1
