"""Replay the issued certificates in isolated native scenes without replanning."""
from copy import deepcopy
import gzip
from hashlib import sha256
import json
import os
from pathlib import Path
import time

import numpy as np
import pytest

from test_joint_operation_endpoints_native import native_stack


def certified(path, certificate):
    from luggage_msgs.srv import ValidateRouteV2
    from rclpy.serialization import deserialize_message
    root = path / 'boundaries'
    for row in (root / 'boundaries.jsonl').read_text().splitlines():
        item = json.loads(row)
        if item['boundary'] == 'certification_request':
            request = gzip.decompress((root / item['file']).read_bytes())
        if item['boundary'] == 'certification_response':
            response = gzip.decompress((root / item['file']).read_bytes())
            if sha256(request + response).hexdigest() == certificate:
                return deserialize_message(request, ValidateRouteV2.Request)
    pytest.fail('missing issued certificate')


def validate(stack, request, name):
    from rclpy.serialization import serialize_message
    from luggage_planning.joint_operation.certification import _valid_response
    digests = [sha256(serialize_message(s)).hexdigest() for s in request.load_state_scenes]
    request.scene_digest = sha256(json.dumps(digests).encode()).hexdigest()
    request.request_id += '-' + name
    request.budget_s = 10.
    stack.record('certification', name + '_request', serialize_message(request))
    pending = stack.certifier.client.call_async(request)
    deadline = time.monotonic() + 12
    while not pending.done() and time.monotonic() < deadline:
        time.sleep(.01)
    assert pending.done()
    response = pending.result()
    stack.record('certification', name + '_response', serialize_message(response))
    assert response.result == 0
    if name in ('closure', 'limit'):
        assert not response.all_valid
        reason = 'COLLISION' if name == 'closure' else 'JOINT_LIMIT'
        assert any(r.reason == reason for r in response.leg_results)
    else:
        assert not _valid_response(response, request, stack.model.model_sha256)
        wrong = deepcopy(request)
        wrong.scene_digest = '0' * 64
        assert _valid_response(response, wrong, stack.model.model_sha256) == 'CERTIFICATION_IDENTITY_MISMATCH'


def add_column(request, point, closed):
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive
    from luggage_packing.height_envelope import build_height_envelope
    # A high return leaves a tunnel on the native grid. The envelope closes it.
    states = np.ones((32, 1, 1), np.uint8)
    states[24] = 2
    mask = states == 2
    envelope = build_height_envelope(source='overhead', active=np.ones_like(mask),
        states=states, closed=mask, origin_xyz=(point.x-.025, point.y-.025, .5),
        resolution_m=.05, ceiling_z=2.1, box_height_m=.18)
    indices = np.flatnonzero(envelope.blocked if closed else mask)
    assert np.all(np.diff(indices) == 1) and envelope.added.sum() == 24
    pose = Pose()
    pose.orientation.w = 1.
    pose.position.x, pose.position.y = point.x, point.y
    pose.position.z = .5 + (indices[0] + indices[-1] + 1) * .025
    obj = CollisionObject(id='overhead')
    obj.header.frame_id = 'world'
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.05, .05, len(indices)*.05])]
    obj.primitive_poses = [pose]
    for scene in request.load_state_scenes:
        scene.world.collision_objects.append(obj)


@pytest.mark.skipif(not os.getenv('G10_PAIR'), reason='requires isolated captured pair')
def test_same_paths(native_stack):
    from luggage_msgs.srv import PrepareJointOperationV2
    from rclpy.serialization import deserialize_message
    from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX
    root = Path(os.environ['G10_PAIR'])
    for index in (1, 2):
        captured = []
        for mode in ('native', 'envelope'):
            path = root / (mode + '-1') / 'preparation'
            raw = (path / f'arrival{index}.response.cdr').read_bytes()
            plan = deserialize_message(raw, PrepareJointOperationV2.Response).plan
            captured.append((plan, certified(path, plan.certificate_id)))
        (original, exact), (study, route) = captured
        assert original.map_revision == study.map_revision
        assert original.world_from_settled_box == study.world_from_settled_box
        assert original.world_from_pick_box == study.world_from_pick_box
        assert len(route.load_state_scenes) == len(exact.load_state_scenes) == 3
        for scene, baseline in zip(route.load_state_scenes, exact.load_state_scenes):
            objects = [o for o in baseline.world.collision_objects if o.id.startswith(COLUMN_PREFIX)]
            keep = [o for o in scene.world.collision_objects if not o.id.startswith(COLUMN_PREFIX)]
            if index == 2:
                assert len(objects) == 3 and len(scene.world.collision_objects) - len(keep) == 1
            scene.world.collision_objects = keep + objects
        validate(native_stack, route, 'exact' + str(index))
        if index == 1:
            outside = deepcopy(route)
            for leg in outside.legs:
                for j in range(0, len(leg.sample_positions_flat), len(leg.joint_names)):
                    leg.sample_positions_flat[j] += 20.
                for knot in leg.knots.points:
                    knot.positions[0] += 20.
            validate(native_stack, outside, 'limit')
            for closed in (False, True):
                trial = deepcopy(route)
                add_column(trial, study.world_from_pick_box.position, closed)
                validate(native_stack, trial, 'closure' if closed else 'open')
