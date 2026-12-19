"""One robot, two detector acquisitions, two measured Grid G snapshots. No execution."""
from copy import deepcopy
import json
import os
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_pickup_prepare_bridge import pickup_detector, native_stack, prepare_stack, check


def render_settled(grid, pose, size):
    """Ray/OBB slab intersections against the box returned by the first plan."""
    origin = np.asarray(grid.origin)
    xyz = pose.position
    q = pose.orientation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    # Densify the second scan so corner cells are observed from sub-grid angles.
    xy = np.arange(-3.,3.001,.025)
    xx, yy = np.meshgrid(xy,xy)
    grid.points = np.column_stack((xx.ravel(),yy.ravel(),np.full(xx.size,.2)))
    local_origin = rotation.inv().apply(origin - [xyz.x, xyz.y, xyz.z])
    rays = grid.points - origin
    directions = rotation.inv().apply(rays)
    half = np.asarray(size) * .5
    with np.errstate(divide='ignore', invalid='ignore'):
        a = (-half-local_origin)/directions
        b = (half-local_origin)/directions
    start = np.min([a,b],axis=0).max(axis=1)
    stop = np.max([a,b],axis=0).min(axis=1)
    visible = (start <= stop) & (start > 0) & (start < 1)
    assert visible.any()
    grid.points[visible] = origin + rays[visible] * start[visible,None]
    np.savez_compressed(grid.directory/'second_view.npz', points=grid.points, origin=origin)
    grid.clock_ns += 999_999_997
    for _ in range(3):
        grid.observe()
    receipt = grid.snapshot_receipt()
    assert receipt['occupied'] > 0
    return receipt


@pytest.mark.skipif(not os.getenv('JOINT_NATIVE_ENDPOINT_EXECUTABLE'), reason='native gate only')
@pytest.mark.parametrize('prepare_stack', ['pickup_detector_dense'], indirect=True)
def test_two_arrivals(prepare_stack, pickup_detector):
    from rclpy.serialization import serialize_message
    f = prepare_stack
    request = deepcopy(f.request)
    request.slots[0].pose.position.y = -.38
    request.budget_s = 30.
    reports = []
    study = os.environ.get('G10_READONLY_TEST') == 'envelope'
    if study:
        f.root.study_scene_sink = reports.append
    results = []
    for index in range(2):
        if index:
            obs = render_settled(f.g_map, plan.world_from_settled_box, f.domain.box_wdh)
            joints = deepcopy(f.messages[-1])
            joints.header.stamp.sec = 13
            request.robot_state_stamp_ns = obs['stamp_ns']
            request.expected_map_revision = obs['revision']
            request.request_id = 'arrival-2'
            request.observation_id = 'second-view'
            frame, domain = pickup_detector.observe(f.pickup_tcp, joints.header.stamp, 'bridge-2', 4)
            request.detection = frame.box
            request.generation = frame.generation
            assert domain.instance_id != f.domain.instance_id and frame.generation == 4
            request.slots[0].pose.position.x = .55
            request.slots[0].pose.position.y = 0.
            request.slots[0].identity.request_id = request.request_id
            for _ in range(5):
                f.publishers[-1].publish(joints)
                time.sleep(.04)
        request.detection.suction_candidates = request.detection.suction_candidates[:1]
        assert request.detection.suction_candidates
        prefix = f.directory / f'arrival{index+1}'
        prefix.with_suffix('.request.cdr').write_bytes(serialize_message(request))
        result = f.call(request)
        prefix.with_suffix('.response.cdr').write_bytes(serialize_message(result))
        prefix.with_suffix('.trace.json').write_text(result.trace_json)
        assert result.success and result.reason == 'PLAN_READY', result.reason
        plan = result.plan
        assert plan.certificate_id and len(plan.legs)==6
        assert all(leg.trajectory.trajectory.points for leg in plan.legs)
        started = time.monotonic()
        provenance = check(f, plan)
        review_s = time.monotonic() - started
        assert review_s <= 20 and result.elapsed_s <= 30
        for field, value in (('plan_digest', '0'*64), ('snapshot_id', 'other')):
            altered = deepcopy(plan)
            setattr(altered, field, value)
            assert not check(f, altered).current
        altered = deepcopy(plan)
        altered.legs[0].trajectory.trajectory.points[0].positions[0] = 99.
        assert not check(f, altered).current
        assert provenance.current and provenance.frozen_observation.generation == request.generation
        assert plan.map_revision == request.expected_map_revision
        results.append(dict(review_s=review_s, start=list(plan.start_joints), snapshot=plan.snapshot_id,
                            certificate=plan.certificate_id, digest=plan.plan_digest, revision=plan.map_revision,
                            box=request.detection.suction_candidates[0].instance_id, elapsed_s=result.elapsed_s))
        (f.directory/'two.json').write_text(json.dumps(dict(results=results,scenes=reports),indent=2))
    assert results[0]['start'] == results[1]['start']
    assert all(results[0][k] != results[1][k] for k in ('digest','revision','box'))
    if study:
        assert len(reports)>=2 and all(r['path']=='height_envelope' for r in reports)
        assert reports[-1]['added_cells'] > 0
        assert reports[0]['digest'] != reports[-1]['digest']
