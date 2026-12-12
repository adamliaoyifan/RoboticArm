"""Offline manual handoff checks. Synthetic O, joints and operator, no production actuation."""
from dataclasses import replace
from pathlib import Path
import runpy
from types import SimpleNamespace

import pytest

from luggage_planning.deploy.manual_handoff import (
    ManualScan, read_handoff, read_snapshot, stationary, target_report,
)
from luggage_planning.deploy.manual_preview import owner_id
from packing_case_export import synthetic_snapshot


REGION = [[12,12,0], [15,15,2]]
OWNER = '38' * 16
CALIBRATION = 'a'*64


def manual_scan(captured):
    source = captured.source
    return ManualScan('session', OWNER, 'operator', source.epoch, source.scene_revision,
        source.geometry_hash, source.config_digest, CALIBRATION, 11_000_000_000)


def control():
    return dict(command='preview', session_id='session', operator_id='operator', owner_id=OWNER, epoch='1',
        manual_control_exited=True, empty_confirmed=True, operator_confirmed=True,
        challenge_id='single-use', issued_ns=12_000_000_000)


def admit(scan, captured, confirmation=None, **overrides):
    details = dict(now_ns=12_100_000_000, age_ns=500_000_000, valid=True,
                   owner_id=OWNER, calibration_sha256=CALIBRATION, region=REGION)
    details.update(overrides)
    return scan.admit(captured, confirmation or control(), **details)


@pytest.mark.parametrize('fault', ['manual','payload','confirmation','no_integration','reset','owner',
                                   'stale','calibration','invalid','no_cells','scene'])
def test_invalid_handoff_cannot_become_ready(fault):
    captured = synthetic_snapshot('unknown' if fault == 'no_cells' else 'flat')
    scan = manual_scan(captured)
    confirm = control()
    options = {}
    if fault == 'manual':
        confirm['manual_control_exited'] = False
    if fault == 'payload':
        confirm['empty_confirmed'] = None
    if fault == 'confirmation':
        confirm['operator_confirmed'] = False
    if fault == 'no_integration':
        scan.baseline_observed_revision = captured.source.observed_revision
    if fault == 'reset':
        scan.epoch = confirm['epoch'] = 'new'
    if fault == 'owner':
        options['owner_id'] = 'replacement'
    if fault == 'stale':
        options['now_ns'] = 13_000_000_000
    if fault == 'calibration':
        options['calibration_sha256'] = 'b'*64
    if fault == 'invalid':
        options['valid'] = False
    if fault == 'scene':
        scan.scene_revision = 'other'
    with pytest.raises(ValueError):
        admit(scan, captured, confirm, **options)
    assert scan.phase == 'REFUSED'


def test_target_gap_and_rescan_must_advance_acquisition():
    captured = synthetic_snapshot('below')
    scan = manual_scan(captured)
    report = admit(scan, captured)
    assert scan.phase == 'RESCAN' and report['missing_target_cells'] == 18
    assert report['sample_missing_indices_xyz'][0] == [12,12,0]
    with pytest.raises(ValueError, match='INTEGRATION'):
        admit(scan, captured)
    with pytest.raises(ValueError, match='REGION'):
        target_report(captured.volume, [[-1,0,0], [1,1,1]])


def test_stationary_window_rejects_motion_and_stale_joints():
    q = (1.,)*6
    options = dict(now_ns=150, window_ns=20, age_ns=50, tolerance_rad=.001)
    assert stationary([(120,q),(145,q)], **options) == (145,q)
    for samples in ([(145,q)], [(120,q),(145,(1.1,)*6)], [(20,q),(45,q)], [(145,q),(120,q)]):
        with pytest.raises(ValueError):
            stationary(samples, **options)


def test_graph_identity_needs_one_authoritative_observer():
    node = SimpleNamespace()
    publisher = SimpleNamespace(node_name='uld_occ_observer', node_namespace='/uld_occ_observer',
                                endpoint_gid=list(bytes.fromhex(OWNER)))
    node.get_node_names_and_namespaces = lambda: [('uld_occ_observer','/uld_occ_observer')]
    node.get_service_names_and_types_by_node = lambda *_: [('/uld_occ_observer/'+k,[]) for k in (
        'get_validity', 'get_snapshot', 'read_cells', 'read_surface', 'read_cargo_geometry', 'release_snapshot')]
    node.get_publishers_info_by_topic = lambda _: [publisher]
    assert owner_id(node) == OWNER
    node.get_publishers_info_by_topic = lambda _: [publisher,publisher]
    with pytest.raises(ValueError, match='UNIQUE'):
        owner_id(node)


def fixture_ports(captured, args, monkeypatch):
    """Exercise the real preview request builder and typed plan admission on controlled RPC replies."""
    from luggage_msgs.msg import SuctionTopDomainV2, DetectedLuggage
    from luggage_msgs.srv import PrepareJointOperationV2, CheckPreparedOperationV2
    from luggage_mapping.source import map_source_to_message
    from luggage_perception.frozen_suction_service import binding_to_message
    from luggage_perception.frozen_suction_observation import FrozenObservationBinding
    from luggage_planning.deploy import manual_preview
    from luggage_planning.joint_operation.adapters import operation_plan_to_message
    from moveit_msgs.msg import PlanningScene
    from test_joint_operation_contracts import example_plan, seal_operation_plan
    from uld_occ_observer.msg import UpdateReceipt
    from uld_occ_observer.srv import GetValidity

    ports = manual_preview.PreviewPorts.__new__(manual_preview.PreviewPorts)
    ports.node, ports.args = object(), args
    ports.launch = dict(model_sha256='model')
    ports.calls = []
    ports.now = lambda:12_100_000_000
    ports.open = lambda deadline:manual_scan(captured)
    ports.capture = lambda scan, request, deadline:captured
    valid = GetValidity.Response(state='VALID', epoch=1, generation=captured.source.validity_generation)
    ports.identity = lambda deadline:(OWNER, CALIBRATION, valid)
    ports.scene = lambda deadline:PlanningScene()
    ports.port = SimpleNamespace(current=lambda source, deadline:True)
    ports.measured_joints = lambda:((15, (0.,)*6), [[15,[0.]*6]])
    monkeypatch.setattr(manual_preview, 'owner_id', lambda _:OWNER)
    receipt = UpdateReceipt(status='INTEGRATED', accepted_points=15, hit_keys=10,
        sensor_id='lidar', observation_id='first-scan', input_stamp_ns=captured.source.last_integrated_stamp_ns)
    for name in ('geometry_hash','config_digest','observed_revision'):
        setattr(receipt.identity, name, getattr(captured.source, name))
    receipt.identity.epoch = int(captured.source.epoch)
    ports.receipts = [receipt]
    box = DetectedLuggage(id='box')
    box.header.stamp.nanosec = 12
    ports.measured_box = lambda *_:(box,SuctionTopDomainV2(generation=2, domain_sha256='observation'))
    def rpc(name, service, request, deadline):
        ports.calls.append(name)
        if name == '/joint_operation/prepare':
            draft = example_plan()
            i = replace(draft.identity, request_id=request.request_id, scene_revision=captured.source.scene_revision,
                        geometry_hash=captured.source.geometry_hash)
            legs = tuple(replace(leg,trajectory_request_id=i.request_id,
                                 trajectory_scene_revision=i.scene_revision) for leg in draft.legs)
            plan = seal_operation_plan(replace(draft,identity=i,legs=legs))
            assert request.placement_task_mode == args.placement_mode and not request.slots
            return PrepareJointOperationV2.Response(success=True,
                plan=operation_plan_to_message(plan,i,plan.plan_digest),trace_json='[]')
        assert name == '/joint_operation/check_prepared'
        binding = FrozenObservationBinding(request.plan.request_id,'observation','retained',
            'box',2,12,'contact','domain','quality','samples')
        return CheckPreparedOperationV2.Response(current=True, frozen_observation=binding_to_message(binding),
                                                 map_source=map_source_to_message(captured.source))
    ports.rpc = rpc
    return ports


@pytest.mark.parametrize('mode, world', [('floor','flat'), ('stack','flat'), ('floor','below')])
def test_typed_preview_without_execute(tmp_path, monkeypatch, mode, world):
    from ament_index_python.packages import get_package_prefix
    from packing_case_export import write_snapshot, read_snapshot as read_case
    installed = Path(get_package_prefix('luggage_planning'))/'lib/luggage_planning/manual_handoff.py'
    session_type = runpy.run_path(str(installed))['Session']
    captured = synthetic_snapshot(world)
    args = SimpleNamespace(out=tmp_path, service_timeout_s=2., max_age_ms=500, region=REGION, placement_mode=mode,
        stationary_tolerance_rad=.001, candidate_limit=8, prepare_budget_s=5., scene_sha256='c'*64)
    ports = fixture_ports(captured, args, monkeypatch)
    session = session_type(ports, args)
    session.command(dict(control(), challenge_id=session.challenge))
    if world == 'below':
        assert session.scan.phase == 'RESCAN' and not ports.calls
        return
    assert ports.calls == ['/joint_operation/prepare', '/joint_operation/check_prepared']
    folder = session.scan.preview
    row = read_handoff(folder)
    assert row['arrival_id'] == 'box' and row['placement_mode'] == mode
    restored = read_snapshot(folder)
    assert restored == captured
    write_snapshot(tmp_path/'case', restored, case_id=row['request_id'], session=row['session_id'],
        tick=0, scene={}, prepare_request_cdr=(folder/'prepare.cdr').read_bytes())
    assert read_case(tmp_path/'case') == captured
    if mode == 'floor':
        session.command(dict(command='rescan'))
        with pytest.raises(ValueError, match='REVOKED'):
            read_handoff(folder)
    else:
        (folder/'checked.cdr').write_bytes(b'changed')
        with pytest.raises(ValueError, match='ARTIFACT_CHANGED'):
            read_handoff(folder)


def test_rescan_accepts_only_a_new_same_owner_acquisition(monkeypatch):
    from luggage_mapping import observer
    previous = synthetic_snapshot('below')
    scan = manual_scan(previous)
    admit(scan, previous)
    assert scan.phase == 'RESCAN'
    assemble = observer.assemble_snapshot
    def newer(config, identity, *args, **kwargs):
        return assemble(config, dict(identity, map_revision=8, observed_revision=10,
            last_integrated_stamp_ns=13_000_000_000), *args, **kwargs)
    monkeypatch.setattr(observer, 'assemble_snapshot', newer)
    current = synthetic_snapshot('flat')
    report = admit(scan, current, dict(control(), issued_ns=13_000_000_000), now_ns=13_100_000_000)
    assert not report['missing_target_cells'] and scan.phase == 'READY'


def test_lease_issuer_bound_to_real_ros_publisher_gid(tmp_path, monkeypatch):
    import rclpy
    from rclpy.context import Context
    from uld_occ_observer.msg import UpdateReceipt
    from uld_occ_observer.srv import GetSnapshot, GetValidity, ReadCells, ReadSurface, ReadCargoGeometry, ReleaseSnapshot

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'ros'))
    context = Context()
    rclpy.init(args=[], context=context, domain_id=161)
    sensor = rclpy.create_node('uld_occ_observer', namespace='/uld_occ_observer', context=context)
    client = rclpy.create_node('scan_read_only_test', context=context)
    try:
        for name, service in (('get_validity', GetValidity), ('get_snapshot', GetSnapshot),
                ('read_cells', ReadCells), ('read_surface', ReadSurface),
                ('read_cargo_geometry', ReadCargoGeometry), ('release_snapshot', ReleaseSnapshot)):
            sensor.create_service(service, name, lambda request, response:response)
        publisher = sensor.create_publisher(UpdateReceipt,'receipts',10)
        first = owner_id(client)
        assert first
        client.create_publisher(UpdateReceipt, '/uld_occ_observer/receipts', 10)
        with pytest.raises(ValueError, match='UNIQUE'):
            owner_id(client)
        sensor.destroy_publisher(publisher)
        with pytest.raises(ValueError, match='OWNER'):
            owner_id(client)
    finally:
        sensor.destroy_node()
        client.destroy_node()
        context.try_shutdown()


def test_scan_export_is_never_a_preview(tmp_path):
    from luggage_planning.deploy.manual_handoff import export_scan
    capture = synthetic_snapshot('below')
    scan = manual_scan(capture)
    folder = tmp_path/'scan'
    export_scan(folder, scan, capture, b'fixture-integration')
    assert read_snapshot(folder) == capture
    with pytest.raises(ValueError, match='UNKNOWN_PREVIEW_VERSION'):
        read_handoff(folder)
    with pytest.raises(FileExistsError):
        export_scan(folder, scan, capture, b'fixture-integration')
