"""Offline controls for the N04 map probe driver: no live world, no ROS graph."""
import json

import numpy as np
import pytest

from luggage_newton.inputs import RELEASE
from newton_map_probe import (MASK_ATTACHED, MASK_NONE, MASK_PENDING, MASK_STARTUP_ID,
                              PLAN_ROLES, PORTAL_ROLE, ProbeBlocked, Timeline, build_route,
                              camera_verdict, current_box_identity,
                              integrated_after, load_inputs, mask_request, offset_release,
                              receipt_record, require_progress, require_ros88,
                              vacuum_request)

SYNTHETIC_URDF = """
<robot name="probe">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/>
  <link name="l4"/><link name="l5"/><link name="l6"/><link name="suction_contact_frame"/>
  <joint name="elfin_joint1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0.1 0 0.2"/><axis xyz="0 0 1"/>
    <limit lower="-3.1416" upper="3.1416"/></joint>
  <joint name="elfin_joint2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0.1 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3.1416" upper="3.1416"/></joint>
  <joint name="elfin_joint3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0 0.1 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.1416" upper="3.1416"/></joint>
  <joint name="elfin_joint4" type="revolute"><parent link="l3"/><child link="l4"/>
    <origin xyz="0.1 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3.1416" upper="3.1416"/></joint>
  <joint name="elfin_joint5" type="revolute"><parent link="l4"/><child link="l5"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-3.1416" upper="3.1416"/></joint>
  <joint name="elfin_joint6" type="revolute"><parent link="l5"/><child link="l6"/>
    <origin xyz="0.1 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-3.1416" upper="3.1416"/></joint>
  <joint name="tool" type="fixed"><parent link="l6"/><child link="suction_contact_frame"/>
    <origin xyz="0 0 0.05"/></joint>
</robot>
"""

ROWS = [[.1*i, -.15*i, .2*i, -.25*i, .3*i, -.35*i] for i in range(9)]
PORTAL = [2.0789, -1.5554, -1.6905, 3.2008, 2.0754, -.0076]
INPUTS = dict(names=['elfin_joint%d' % i for i in range(1, 7)], rows=ROWS, portal=PORTAL,
              urdf_xml=SYNTHETIC_URDF)


def test_route_plan_a_matches_pr09c_shape():
    plan = build_route(INPUTS, 'A')
    assert [role for role, _ in plan] == PLAN_ROLES
    assert len(plan) == 15
    assert dict(plan)['portal_survey'] == PORTAL == dict(plan)['portal_after_release']
    assert dict(plan)['1'] == ROWS[1] and dict(plan)['home'] == ROWS[0]
    # Release row keeps the PR09c joint-6 tweak done by load_inputs; build_route is pure.
    assert dict(plan)['8'] == ROWS[8]


def test_route_plan_b_changes_only_the_release_row():
    offset = [v+.05 for v in ROWS[8]]
    a = dict(build_route(INPUTS, 'A'))
    b = dict(build_route(INPUTS, 'B', release_row=offset))
    assert a['8'] == ROWS[8] and b['8'] == offset
    assert [k for k, v in a.items() if v != b[k]] == ['8']


def test_offset_release_tracks_world_offset_exactly():
    q, info = offset_release(SYNTHETIC_URDF, ROWS[8], .02, .01)
    expected = (.02**2+.01**2)**.5
    assert info['ok'] and info['moved_m'] == pytest.approx(expected, rel=1e-9)
    from luggage_planning.motion.offline_ik import Urdf
    urdf = Urdf(SYNTHETIC_URDF)
    path = urdf.path_to('suction_contact_frame')
    base = urdf.tcp(np.asarray(ROWS[8]), path)
    moved = urdf.tcp(np.asarray(q), path)
    assert np.linalg.norm(moved[:3, 3]-base[:3, 3]-[.02, .01, 0.]) <= 1e-3
    assert np.linalg.norm(moved[:3, :3]-base[:3, :3]) <= 1e-3


def test_offset_release_zero_offset_is_identity():
    q, info = offset_release(SYNTHETIC_URDF, ROWS[8], 0., 0.)
    assert q == ROWS[8] and info['ok']


def test_offset_release_beyond_reach_is_blocked_before_motion():
    with pytest.raises(ProbeBlocked, match='unreachable'):
        offset_release(SYNTHETIC_URDF, ROWS[8], 5., 0.)


def test_integrated_after_filters_status_and_wall_time():
    records = [dict(status='INTEGRATED', wall_ns=10), dict(status='ACCEPTED', wall_ns=20),
               dict(status='INTEGRATED', wall_ns=30)]
    assert [r['wall_ns'] for r in integrated_after(records, 15)] == [30]
    assert len(integrated_after(records, 0)) == 2


def test_require_progress_rejects_stalled_or_regressed_map():
    before = dict(map_revision=4, observed_revision=6)
    require_progress(before, dict(map_revision=5, observed_revision=7))
    with pytest.raises(ProbeBlocked, match='map_revision'):
        require_progress(before, dict(map_revision=4, observed_revision=7))
    with pytest.raises(ProbeBlocked, match='observed_revision'):
        require_progress(before, dict(map_revision=5, observed_revision=5))


def test_camera_verdict_requires_every_stream():
    camera_verdict(dict(color=3, depth=4, color_info=5, depth_info=6), 3)
    with pytest.raises(ProbeBlocked, match='depth'):
        camera_verdict(dict(color=3, depth=1, color_info=3, depth_info=3), 3)


def test_vacuum_request_binds_identity_and_measured_box():
    identity = dict(model_name='carryon_42_1', generation=2)
    attach = vacuum_request(identity, 1_000_000_000, True)
    assert attach.enable and attach.request_id == 'attach'
    assert attach.box_id == 'carryon_42_1' and attach.generation == 2
    assert attach.scene_revision == RELEASE
    box = attach.measured_box
    assert box.id == 'carryon_42_1' and box.header.frame_id == 'world'
    assert (box.width, box.depth, box.height) == (.55, .4, .25)
    assert box.height_source == 1 and box.height_valid
    assert box.header.stamp.sec == 1 and box.header.stamp.nanosec == 0
    release = vacuum_request(identity, 2_000_000_000, False)
    assert not release.enable and release.request_id == 'release'
    assert release.scene_revision == RELEASE and release.measured_box.width == 0.


def test_require_ros88_guard():
    require_ros88(dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='88'))
    with pytest.raises(SystemExit, match='ROS 88'):
        require_ros88(dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='7'))
    with pytest.raises(SystemExit, match='ROS 88'):
        require_ros88({})


def test_timeline_writes_jsonl_and_survives_crash(tmp_path):
    timeline = Timeline(tmp_path/'timeline.jsonl')
    start = timeline.append(10_000_000, 'graph', 'begin')
    assert start['wall_ns'] > 0
    timeline.append(20_000_000, 'cycle', '2', status=4, code=0)
    timeline.close()
    rows = [json.loads(line) for line in (tmp_path/'timeline.jsonl').read_text().splitlines()]
    assert rows[0]['sim_ns'] == 10_000_000 and rows[1]['phase'] == 'cycle'
    assert rows[1]['status'] == 4 and 'wall_ns' in rows[0]


def test_receipt_record_flattens_identity_for_monitoring():
    from uld_occ_observer.msg import SnapshotIdentity, UpdateReceipt
    msg = UpdateReceipt()
    msg.status = 'INTEGRATED'
    msg.sensor_id = 'mid360'
    msg.observation_id = 'obs-7'
    msg.input_stamp_ns = 123
    msg.identity = SnapshotIdentity()
    msg.identity.epoch = 5
    msg.identity.map_revision = 7
    msg.identity.observed_revision = 8
    msg.identity.geometry_hash = 'g' * 64
    msg.raw_points = 100
    msg.accepted_points = 90
    msg.free_keys = 10
    msg.hit_keys = 1
    msg.changed_keys = 2
    msg.occupancy_changed_keys = 1
    msg.rebuilt_blocks = 0
    record = receipt_record(msg, 999)
    assert record['status'] == 'INTEGRATED' and record['wall_ns'] == 999
    assert record['identity'] == dict(epoch=5, map_revision=7, observed_revision=8,
                                      geometry_hash='g' * 64)
    assert record['accepted_points'] == 90
    assert integrated_after([record], 0) == [record]
    assert integrated_after([record], 1000) == []


def test_current_box_identity_parses_schema2_payload():
    import json as json_module
    identity = current_box_identity(json_module.dumps(
        dict(schema=2, id='carryon_42_1', generation=3)))
    assert identity == dict(model_name='carryon_42_1', generation=3)
    with pytest.raises(ValueError, match='payload'):
        current_box_identity(json_module.dumps(dict(schema=1, id='x', generation=1)))
    with pytest.raises(ValueError, match='payload'):
        current_box_identity(json_module.dumps(dict(schema=2, id='', generation=1)))
    with pytest.raises(ValueError, match='payload'):
        current_box_identity(json_module.dumps(dict(schema=2, id='x', generation=0)))
    with pytest.raises(json_module.JSONDecodeError):
        current_box_identity('not-json')


def test_camera_verdict_rejects_absent_topic():
    with pytest.raises(ProbeBlocked):
        camera_verdict({'color': 10}, 3)


def test_mask_request_shapes_follow_the_barrier_contract():
    startup = mask_request(MASK_NONE, MASK_STARTUP_ID)
    assert startup == dict(state=0, operation_id=MASK_STARTUP_ID, tool_frame='', geometry=None)
    arm = mask_request(MASK_PENDING, 'A-attach')
    assert arm['state'] == 1 and arm['geometry'] is None
    from luggage_msgs.msg import AttachmentGeometryV2
    measured = AttachmentGeometryV2(tool_box_translation=[0., 0., .125])
    attach = mask_request(MASK_ATTACHED, 'A-attach', 'suction_contact_frame',
                          measured)
    assert attach['state'] == 2 and attach['tool_frame'] == 'suction_contact_frame'
    assert attach['geometry'] is measured
    release_pending = mask_request(MASK_PENDING, 'A-release')
    release_done = mask_request(MASK_NONE, 'A-release')
    assert release_pending['operation_id'] == release_done['operation_id']
    assert release_done['state'] == 0


def test_load_inputs_pins_pr09c_route_and_fk_assets(tmp_path):
    route = tmp_path/'route.txt'
    np.savetxt(route, ROWS)
    fk = tmp_path/'fk'
    fk.mkdir(parents=True)
    (fk/'report.json').write_text(json.dumps(dict(validation=dict(
        joint_order=['elfin_joint%d' % i for i in range(1, 7)],
        poses={PORTAL_ROLE: dict(values=PORTAL)}))))
    (fk/'scene.urdf').write_text(SYNTHETIC_URDF)
    inputs = load_inputs(tmp_path, route)
    assert inputs['rows'][8][5] == pytest.approx(ROWS[8][5]+.01)
    assert inputs['rows'][7][5] == pytest.approx(ROWS[7][5])
    assert inputs['portal'] == PORTAL and inputs['urdf_xml'] == SYNTHETIC_URDF
    plan = build_route(inputs, 'A')
    assert dict(plan)['8'][5] == pytest.approx(ROWS[8][5]+.01)
    _, info = offset_release(inputs['urdf_xml'], inputs['rows'][8], .02, 0.)
    assert info['ok']


def test_wait_for_clock_name(monkeypatch):
    from types import SimpleNamespace
    import newton_map_probe as probe

    names = iter([['_NODE_NAME_UNKNOWN_'], ['newton_world']])
    node = SimpleNamespace(get_publishers_info_by_topic=lambda _: [
        SimpleNamespace(node_name=n) for n in next(names)],
        count_publishers=lambda _: 1)
    monkeypatch.setattr(probe.rclpy, 'spin_once', lambda *a, **kw: None)
    probe.wait_sources(node, probe.time.monotonic() + 1)
    for publishers, joints in [(['other'], 1), (['newton_world'] * 2, 1),
                               (['newton_world'], 2), (['_NODE_NAME_UNKNOWN_'], 1)]:
        names = iter([publishers])
        node.count_publishers = lambda _: joints
        with pytest.raises(ProbeBlocked):
            probe.wait_sources(node, 0 if publishers == ['_NODE_NAME_UNKNOWN_'] else float('inf'))
