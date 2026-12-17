"""Read-only two-load session with typed ROS messages and offline Prepare replies."""
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import sys
from types import SimpleNamespace as Row

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT/p) for p in ('deployment_ws/scripts/packing_review', 'src/luggage_planning/test',
                'src/luggage_planning/scripts', 'scripts/production')]

from arrival import Arrival, PickupIdentity, guarded_ports
from operator_session import configure_preview, review_record
from report import SITE, verified_plan
from manual_handoff import Session
from sensor_msgs.msg import JointState
from test_manual_handoff import control, fixture_ports
from test_joint_operation_contracts import example_plan, seal_operation_plan, OPERATION_JOINTS
from packing_case_export import synthetic_snapshot
from luggage_mapping.source import map_source_to_message
from luggage_msgs.msg import DetectedLuggage
from luggage_msgs.srv import CheckPreparedOperationV2, DetectLuggage, PrepareJointOperationV2
from luggage_perception.frozen_suction_observation import FrozenObservationBinding
from luggage_perception.frozen_suction_service import binding_to_message
from luggage_perception.observed_suction_domain import ObservedSuctionDomain
from luggage_perception.pickup_floor import PickupFloorSession
from luggage_perception.top_support_estimator import TopSurfaceEstimate, TopSupportConfig
from luggage_perception.ros_suction_domain import domain_to_message
from luggage_planning.deploy.manual_handoff import read_handoff, read_snapshot
from luggage_planning.deploy.manual_preview import PreviewPorts
from luggage_planning.joint_operation.adapters import operation_plan_to_message
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits


PROFILE = 'e'*64
IDENTITY = (0., 0., 0., 1.)
DOWN = (1., 0., 0., 0.)
SIZE = (.24, .20, .20)
DETECT = '/luggage_detector/detect_luggage'
PREPARE = '/joint_operation/prepare'
CHECK = '/joint_operation/check_prepared'


def observed_map(index, fault):
    import packing_case_export
    from luggage_mapping import observer
    assemble = observer.assemble_snapshot
    grid = np.ones((50,40,40), dtype=np.uint8)
    if index == 2 and fault != 'empty':
        grid[:10,15:25,5:17] = 2
    if fault in ('unknown', 'obstacle'):
        grid[:24,15:25,23:35] = 0 if fault == 'unknown' else 2

    def capture(config, source, *args, **kwargs):
        if index == 2:
            source.update(last_integrated_stamp_ns=13_000_000_000, observed_revision=10,
                          map_revision=7 if fault == 'stale' else 8)
        return assemble(config, source, *args, **kwargs)

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(observer, 'assemble_snapshot', capture)
        patch.setattr(packing_case_export, 'cells', lambda _:grid)
        return synthetic_snapshot('free')


def prepare(snapshot, request, index, stamp):
    """Run placement admission. The certificate and joint knots are fixtures, not IK."""
    source = snapshot.source
    x = -.18 if index == 1 else .18
    settled = Transform((x, 0., .63), IDENTITY)
    geometry = freeze_geometry(SIZE, (0., 0., .10), DOWN, EnvelopeLimits(0., (0.,)*3, (0.,)*2, 0.))
    gate = BoundPlacementAdmission(snapshot.surface, snapshot.volume, Transform((0.,)*3, IDENTITY),
                                   release_gap_m=.05)
    decision = gate.check(geometry, settled)
    if not decision['accepted']:
        return PrepareJointOperationV2.Response(reason=decision['reason'])
    draft = example_plan()
    identity = replace(draft.identity, request_id=request.request_id, scene_revision=source.scene_revision,
        geometry_hash=source.geometry_hash, map_revision=source.map_revision,
        observation_stamp_ns=stamp, observation_id=request.observation_id, generation=request.generation,
        robot_state_stamp_ns=request.robot_state_stamp_ns)
    legs = tuple(replace(leg, trajectory_request_id=identity.request_id,
                         trajectory_scene_revision=identity.scene_revision,
                         robot_state_stamp_ns=identity.robot_state_stamp_ns) for leg in draft.legs)
    plan = seal_operation_plan(replace(draft, identity=identity, legs=legs, predicted_attachment=geometry,
        world_from_pick_box=Transform((1.,0.,.9), IDENTITY), world_from_place_tool=Transform((x,0.,.78), DOWN),
        world_from_place_box=Transform((x,0.,.68), IDENTITY), world_from_settled_box=settled))
    return PrepareJointOperationV2.Response(success=True, reason='PLAN_READY',
        plan=operation_plan_to_message(plan, identity, plan.plan_digest), trace_json='[]')


class OfflinePorts(PreviewPorts):
    def rpc(self, name, service, request, deadline):
        self.calls.append(name)
        [domain] = self.domains
        if name == DETECT:
            box = DetectedLuggage(id='box', header=domain.header, pose=domain.box_pose_world,
                width=SIZE[0], depth=SIZE[1], height=SIZE[2], height_valid=True, top_surface_valid=True,
                height_source=DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT)
            return DetectLuggage.Response(success=True, luggage=[box])
        if name == PREPARE:
            assert request.observation_id == domain.domain_sha256
            assert request.expected_map_revision == self.snapshot.source.map_revision
            return prepare(self.snapshot, request, self.index, self.stamp)
        assert name == CHECK
        binding = FrozenObservationBinding(request.plan.request_id, domain.domain_sha256, 'retained',
            'box', domain.generation, self.stamp, 'contact', domain.domain_sha256, 'quality', 'samples')
        return CheckPreparedOperationV2.Response(current=True, frozen_observation=binding_to_message(binding),
                                                map_source=map_source_to_message(self.snapshot.source))


def ports_for(folder, monkeypatch, floor, index, fault=''):
    scene = folder/'scene.yaml'
    config = yaml.safe_load(SITE.read_text())
    config['static_transforms'][0].update(translation=[0.,0.,0.], rotation_rpy=[0.,0.,0.])
    scene.write_text(yaml.safe_dump(config))
    args = Row(out=folder, service_timeout_s=2., stationary_window_ms=100, max_age_ms=500, region=[[0,0,0],[2,2,2]],
               placement_mode='stack', stationary_tolerance_rad=.001, candidate_limit=8,
               prepare_budget_s=5., scene_sha256=sha256(scene.read_bytes()).hexdigest())
    snapshot = observed_map(index, fault)
    fixture = fixture_ports(snapshot, args, monkeypatch)
    cls = guarded_ports(OfflinePorts)
    ports = cls.__new__(cls)
    vars(ports).update({k:v for k,v in vars(fixture).items() if k not in ('rpc','measured_box','measured_joints')})
    ports.snapshot, ports.index = snapshot, index
    ports.stamp = snapshot.source.last_integrated_stamp_ns
    ports.now = lambda: ports.stamp + 100_000_000
    ports.joints = [JointState(name=list(OPERATION_JOINTS), position=[0.]*6) for _ in range(2)]
    for joint, stamp in zip(ports.joints, (ports.stamp, ports.now())):
        joint.header.stamp.sec, joint.header.stamp.nanosec = divmod(stamp, 10**9)
    if fault == 'motion':
        ports.joints[1].position[0] = .1
    ports.node = Row(create_subscription=lambda *args:None, count_publishers=lambda topic:1)
    ports.launch.update(profile_sha256=PROFILE, scene_config=str(scene))
    ports.pickup = PickupIdentity(ports.node, ports.launch)
    ports.arrival = arrival = Arrival(ports.node)
    arrival.instance_id, arrival.generation = f'load-{index}', index
    arrival.publisher, arrival.opened_ns = object(), ports.stamp - 100_000_000
    x, y = np.mgrid[.7:1.3:.01, -.3:.3:.01].reshape(2, -1)
    cloud = np.column_stack([x, y, np.full(len(x), .8)])
    top = TopSurfaceEstimate(np.array([1.,0.]), 1., 0., SIZE[0], SIZE[1], 1.)
    support = floor.support(cloud, top, stamp_ns=ports.stamp, identity=PROFILE, config=TopSupportConfig())
    assert top.top_z - support.support_z == pytest.approx(SIZE[2])
    record = ObservedSuctionDomain('box', arrival.instance_id, index, ports.stamp, 'world', 1, 'contact',
        (1.,0.,.9), IDENTITY, SIZE, (1.,0.,0.), (0.,1.,0.), (0.,0.,1.), -1., (.88,-.1),
        .01, (24,20), bytes([1])*480)
    ports.domains = [] if fault == 'no_domain' else [domain_to_message(record)]
    def timeout(**kwargs):
        raise TimeoutError('NO_FEEDBACK')
    ports.executor = Row(spin_once=timeout)
    ports.pickup.messages.append(Row(data=json.dumps(dict(instance_id=arrival.instance_id, generation=index,
        stamp_ns=ports.stamp, profile_sha256='d'*64 if fault == 'digest' else PROFILE,
        floor_sha256='b'*64 if fault == 'floor' else floor.reference.sha256))))
    return ports


def preview(ports, previous=None):
    configure_preview(ports, ports.index, Row(previous_review=previous, static_prescan=None))
    session = Session(ports, ports.args)
    session.command(dict(control(), challenge_id=session.challenge))
    assert session.scan.phase == 'PREVIEW_READY'
    folder = session.scan.preview
    receipt = read_handoff(folder)
    plan, _ = verified_plan(folder, Path(ports.launch['scene_config']), receipt, read_snapshot(folder))
    assert [leg.phase for leg in plan.legs] == ['pick','carry','retreat']
    assert ports.calls == [DETECT, PREPARE, CHECK]
    row = review_record(receipt, ports.index)
    assert row['preview_status'] == 'PLAN_READY' and not row['authorized'] and row['execute_requests'] == 0
    (ports.args.out/'reviewed.json').write_text(json.dumps(row))
    return row


@pytest.mark.parametrize('fault,reason,calls', [
    ('', '', [DETECT, PREPARE, CHECK]),
    ('missing', 'PREVIOUS_REVIEW_REQUIRED', []),
    ('stale', 'POST_PLACEMENT_UPDATE_REQUIRED', []),
    ('empty', 'FIRST_BOX_TOP_NOT_OBSERVED', []),
    ('digest', 'PROFILE_OR_FLOOR_MISMATCH', [DETECT]),
    ('floor', 'FROZEN_FLOOR_CHANGED', [DETECT]),
    ('no_domain', 'NO_FEEDBACK', []),
    ('motion', 'STATIONARY_ARM_UNCONFIRMED', []),
    ('unknown', 'PREPARE_REFUSED', [DETECT, PREPARE]),
    ('obstacle', 'PREPARE_REFUSED', [DETECT, PREPARE]),
])
def test_two_box_session(tmp_path, monkeypatch, fault, reason, calls):
    first, second = tmp_path/'first', tmp_path/'second'
    first.mkdir()
    second.mkdir()
    floor = PickupFloorSession()
    one = preview(ports_for(first, monkeypatch, floor, 1))
    ports = ports_for(second, monkeypatch, floor, 2, fault)
    if fault:
        with pytest.raises((ValueError, TimeoutError), match=reason):
            preview(ports, None if fault == 'missing' else first)
        assert not (second/'reviewed.json').exists()
    else:
        two = preview(ports, first)
        assert one['instance_id'] != two['instance_id']
        assert one['floor_sha256'] == two['floor_sha256'] == floor.reference.sha256
        assert floor.fit_count == floor.issue_count == 1
        assert two['previous_request_id'] == one['request_id']
    assert ports.calls == calls
