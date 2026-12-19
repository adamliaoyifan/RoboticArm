"""Offline measured preparation RPC, real KDL/OMPL checks, no robot or world."""
import copy
import json
import os

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_joint_operation_issuance_native import check
from test_joint_operation_observer_native import observer_owner
from test_joint_operation_preparation_native import native_stack, prepare_stack

pytestmark = [
    pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),
                       reason='explicit isolated native preparation fixture'),
    pytest.mark.parametrize('prepare_stack', [dict(map_backend='observer', search_mode='canonical',
        max_native_candidates=32, search_allowed_orientations=['wdh', 'dwh', 'whd', 'hwd'])], indirect=True),
]


@pytest.mark.parametrize('name,yaw', [('whd', 0), ('hwd', 90)])
def test_depth_up_plan_is_issued_with_frozen_attachment_and_six_legs(prepare_stack, name, yaw):
    from luggage_planning.joint_operation.orientations import placement_orientation
    from rclpy.serialization import serialize_message

    f = prepare_stack
    request = copy.deepcopy(f.request)
    request.request_id = 'depth-up-' + name
    request.budget_s = 30.
    request.candidate_limit = 32
    slot = request.slots[0]
    slot.identity.request_id = request.request_id
    # The synthetic fixture has a measured 20 x 15 x 10 cm box on a 60 cm floor.
    point = slot.pose.position
    point.x, point.y, point.z = .45, .10, .6 + request.detection.depth/2
    q = slot.pose.orientation
    q.x, q.y, q.z, q.w = Rotation.from_euler('xz', [90, yaw], degrees=True).as_quat()
    (f.directory/(name + '-request.cdr')).write_bytes(serialize_message(request))
    result = f.call(request, timeout_s=request.budget_s + 5.)
    (f.directory/(name + '-response.cdr')).write_bytes(serialize_message(result))
    (f.directory/(name + '-trace.json')).write_text(result.trace_json)
    assert result.success and result.reason == 'PLAN_READY', result.reason
    assert len(result.plan.legs) == 6 and len(result.plan.barriers) == 2
    assert check(f, result.plan).current
    plan = f.root.issued.lookup(result.plan.plan_digest)
    settled = plan.world_from_settled_box
    assert placement_orientation(settled).value == name
    up = Rotation.from_quat(settled.quaternion_xyzw).apply((0.,1.,0.))
    assert up == pytest.approx((0.,0.,1.))
    axis = Rotation.from_quat(plan.world_from_place_tool.quaternion_xyzw).apply((0.,0.,1.))
    assert abs(axis[2]) < 1e-8
    held = plan.world_from_pick_tool.inverse().compose(plan.world_from_pick_box)
    release = plan.world_from_place_tool.compose(held)
    assert release.translation == pytest.approx(plan.world_from_place_box.translation)
    assert abs(np.dot(release.quaternion_xyzw, plan.world_from_place_box.quaternion_xyzw)) == pytest.approx(1.)
    (f.directory/(name + '-plan.json')).write_text(json.dumps(dict(
        orientation=name, settled=settled.translation, suction_normal=axis.tolist(),
        digest=plan.plan_digest, certificate=plan.certificate_id, elapsed_s=result.elapsed_s)))
