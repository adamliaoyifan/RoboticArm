"""Behavioral proposal/repair contracts with generated scene and RPC messages."""
from dataclasses import replace
import math
import threading
import time
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject, LinkPadding
from rclpy.serialization import serialize_message, deserialize_message
from rclpy.task import Future
from luggage_msgs.msg import RouteLegResultV2, RouteContact
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.placement_prior.contracts import Snapshot, Transform
from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.connection_guidance import build_occupancy_guide
from luggage_planning.joint_operation.connection_repair import BoundedConnectionRepair
from luggage_planning.joint_operation.geometric_check import (
    GeometricCheck, NativeGeometricPathCheck, geometric_check_request, geometric_check_response,
)


def snapshot(*, occ=True):
    scene = PlanningScene(is_diff=False)
    scene.world.collision_objects = [CollisionObject(id='airport_container_real'),
        CollisionObject(id='joint-operation-placed:one')]
    if occ: scene.world.collision_objects.append(CollisionObject(id='placement-prior-occ-voxel-1'))
    scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
        link_name='suction_contact_frame', object=CollisionObject(id='pickup_box'))]
    scene.link_padding = [LinkPadding(link_name='elfin_link6',padding=.001)]
    scene.allowed_collision_matrix.default_entry_names = ['fixed_link']
    scene.allowed_collision_matrix.default_entry_values = [True]
    return Snapshot('scene',1,'geometry','model',Transform((0.,)*3,(0.,0.,0.,1.)),
                    b'surface',serialize_message(scene))


def q(v): return (float(v),0.,0.,0.,0.,0.)


ROWS = tuple(q(v*.005) for v in range(9))


def good(rows=ROWS):
    return GeometricConnection(True,True,'CHECKED',tuple(rows),len(rows))


class Connector:
    def __init__(self, results): self.results,self.calls = list(results),[]
    def connect(self, scene, start, goal, **kwargs):
        self.calls.append((scene,start,goal,kwargs))
        item = self.results.pop(0)
        return item(scene,start,goal,kwargs) if callable(item) else item


class Checker:
    def __init__(self, results): self.results,self.calls = list(results),[]
    def check(self, scene, rows, **kwargs):
        self.calls.append((scene,rows,kwargs))
        return self.results.pop(0)


def run(connector,checker,**kwargs):
    owner = BoundedConnectionRepair(connector,checker,**kwargs)
    trace=[]
    result = owner.connect(snapshot(),ROWS[0],ROWS[-1],request_id='case',
        deadline=100.,cancelled=lambda:False,trace=trace)
    return result,trace


def test_guide_is_distinct_unqualified_and_preserves_every_other_scene_field():
    source=snapshot(); original=source.scene_cdr
    guide=build_occupancy_guide(source)
    assert guide.identity[0]=='OCCUPANCY_GUIDE_ONLY' and guide.identity!=source.identity
    assert guide.original_identity==source.identity and guide.model_hash==source.model_hash
    assert guide.omitted_object_ids==('placement-prior-occ-voxel-1',)
    actual=deserialize_message(guide.scene_cdr,PlanningScene)
    expected=deserialize_message(source.scene_cdr,PlanningScene)
    expected.world.collision_objects=expected.world.collision_objects[:2]
    assert actual==expected and source.scene_cdr==original
    assert not isinstance(guide,Snapshot)
    with pytest.raises(ValueError,match='ORIGINAL_SNAPSHOT_REQUIRED'):
        geometric_check_request(guide,ROWS,request_id='x',budget_s=1.)


def test_no_generated_occ_does_not_create_a_guide():
    assert build_occupancy_guide(snapshot(occ=False)) is None
    connector=Connector([GeometricConnection(False,False,'DEADLINE')])
    result,_=run(connector,Checker([]),guide_factory=lambda s:None,clock=lambda:0.)
    assert result.reason=='DEADLINE' and len(connector.calls)==1


@pytest.mark.parametrize('first',[good(),GeometricConnection(False,True,'STATE_COLLISION'),
    GeometricConnection(False,False,'CONNECTION_BACKEND_BUSY'),
    GeometricConnection(False,False,'CONNECTION_BACKEND_UNAVAILABLE'),
    GeometricConnection(False,False,'CONNECTION_IDENTITY_MISMATCH')])
def test_nominal_success_or_nonsense_is_never_retried(first):
    connector=Connector([first]); checker=Checker([])
    result,_=run(connector,checker,clock=lambda:0.)
    assert result is first and len(connector.calls)==1 and not checker.calls


@pytest.mark.parametrize('change',[dict(model_hash='other'),dict(original_identity=('foreign',))])
def test_guide_source_or_model_mismatch_refuses(change):
    connector=Connector([GeometricConnection(False,False,'DEADLINE')])
    result,_=run(connector,Checker([]),clock=lambda:0.,
        guide_factory=lambda s:replace(build_occupancy_guide(s),**change))
    assert result.reason=='CONNECTION_GUIDE_IDENTITY_MISMATCH' and len(connector.calls)==1


@pytest.mark.parametrize('rows',[ROWS[1:],(q(2*math.pi),)+ROWS[1:]])
def test_guide_cannot_change_endpoint_or_winding(rows):
    connector=Connector([GeometricConnection(False,False,'DEADLINE'),good(rows)])
    checker=Checker([])
    result,_=run(connector,checker,clock=lambda:0.)
    assert not result.success and not checker.calls


def test_collision_prefix_is_retained_and_repaired_whole_path_rechecked_in_original_scene():
    connector=Connector([GeometricConnection(False,False,'DEADLINE'),good(),good(ROWS[5:])])
    checker=Checker([GeometricCheck(False,True,'COLLISION',6,7),
                     GeometricCheck(True,True,'VALID',checked_states=len(ROWS))])
    result,_=run(connector,checker,clock=lambda:0.)
    assert result.success and result.positions==ROWS
    assert len(connector.calls)==3 and connector.calls[2][1:3]==(ROWS[5],ROWS[-1])
    original=connector.calls[0][0]
    assert connector.calls[2][0] is original
    assert all(call[0] is original for call in checker.calls)
    assert checker.calls[1][1]==ROWS
    assert all(call[3]['deadline']==100. for call in connector.calls)


def test_valid_guide_still_requires_original_scene_native_check():
    connector=Connector([GeometricConnection(False,False,'NO_CONNECTION'),good()])
    checker=Checker([GeometricCheck(True,True,'VALID',checked_states=len(ROWS))])
    result,_=run(connector,checker,clock=lambda:0.)
    assert result.success and len(checker.calls)==1
    assert checker.calls[0][0] is connector.calls[0][0]


@pytest.mark.parametrize('check',[GeometricCheck(False,True,'COLLISION',0,1),
    GeometricCheck(False,False,'BUDGET_EXCEEDED'),GeometricCheck(False,False,'FOREIGN')])
def test_no_prefix_or_incomplete_evidence_never_repairs(check):
    connector=Connector([GeometricConnection(False,False,'DEADLINE'),good()])
    result,_=run(connector,Checker([check]),clock=lambda:0.)
    assert not result.success and len(connector.calls)==2


def test_two_repair_attempts_back_off_within_certified_prefix_and_keep_original_goal():
    fail=GeometricConnection(False,False,'DEADLINE')
    connector=Connector([fail,good(),fail,fail])
    result,_=run(connector,Checker([GeometricCheck(False,True,'COLLISION',7,8)]),clock=lambda:0.)
    assert result.reason=='CONNECTION_REPAIR_INCOMPLETE'
    assert [call[1] for call in connector.calls[2:]]==[ROWS[6],ROWS[3]]
    assert all(call[2]==ROWS[-1] for call in connector.calls)


def test_repaired_path_failure_is_refused_without_more_search():
    connector=Connector([GeometricConnection(False,False,'DEADLINE'),good(),good(ROWS[5:])])
    checker=Checker([GeometricCheck(False,True,'COLLISION',6,7),
                     GeometricCheck(False,True,'COLLISION',7,8)])
    result,_=run(connector,checker,clock=lambda:0.)
    assert not result.success and len(connector.calls)==3


def test_deadline_and_cancellation_prevent_queries():
    connector=Connector([]); checker=Checker([])
    result,_=run(connector,checker,clock=lambda:100.)
    assert result.reason=='CANCELLED_OR_DEADLINE' and not connector.calls
    result=BoundedConnectionRepair(connector,checker).connect(snapshot(),ROWS[0],ROWS[-1],
        request_id='cancel',deadline=time.monotonic()+1.,cancelled=lambda:True,trace=[])
    assert result.reason=='CANCELLED_OR_DEADLINE' and not connector.calls


def test_expiry_after_nominal_stops_before_guide():
    clock=[0.]
    def expires(*args):
        clock[0]=100.
        return GeometricConnection(False,False,'DEADLINE')
    connector=Connector([expires])
    result,_=run(connector,Checker([]),clock=lambda:clock[0])
    assert result.reason=='CANCELLED_OR_DEADLINE' and len(connector.calls)==1


def request(): return geometric_check_request(snapshot(),ROWS,request_id='check',budget_s=1.)


def response(req, *, collision=None):
    count=req.legs[0].n_samples
    leg=RouteLegResultV2(edge_id=req.legs[0].edge_id,valid=collision is None,
        n_samples=count,first_invalid_sample=count if collision is None else collision,
        min_distance_m=[1.]+[float('nan')]*(count-1))
    if collision is not None:
        leg.reason='COLLISION'
        leg.contacts=[RouteContact()]
    return ValidateRouteV2.Response(request_id=req.request_id,route_digest='GEOMETRIC_ONLY/'+req.route_digest,
        scene_digest=req.scene_digest,model_sha256='model',result=0,
        all_valid=collision is None,leg_results=[leg])


def test_geometric_request_binds_full_original_scene_and_every_linear_row():
    req=request(); leg=req.legs[0]
    assert serialize_message(req.load_state_scenes[0])==snapshot().scene_cdr
    assert leg.n_samples==len(ROWS) and list(leg.sample_positions_flat)==[v for row in ROWS for v in row]
    assert len(leg.knots.points)==len(ROWS)
    assert not leg.support_payload_id and not leg.tcp_link and not leg.spatial_check_link
    assert list(req.joint_velocity_limits)==[0.]*6 and list(req.joint_acceleration_limits)==[0.]*6
    assert all(not knot.velocities and not knot.accelerations for knot in leg.knots.points)
    result=geometric_check_response(response(req),req,'model')
    assert result.valid and result.complete and result.checked_states==len(ROWS)


@pytest.mark.parametrize('field',['request_id','route_digest','scene_digest','model_sha256'])
def test_geometric_response_requires_all_bindings(field):
    req=request(); reply=response(req)
    setattr(reply,field,'other')
    assert not geometric_check_response(reply,req,'model').complete


def test_only_complete_collision_response_yields_a_prefix():
    req=request(); reply=response(req,collision=5)
    result=geometric_check_response(reply,req,'model')
    assert result.complete and not result.valid and result.first_invalid_index==5
    reply.result=3
    assert not geometric_check_response(reply,req,'model').complete
    reply.result=0; reply.leg_results[0].contacts=[]
    assert not geometric_check_response(reply,req,'model').complete


@pytest.mark.parametrize('kind',['missing_leg','count','last_index','contacts','clearance'])
def test_incomplete_or_contradictory_valid_response_is_not_adopted(kind):
    req=request(); reply=response(req)
    if kind=='missing_leg': reply.leg_results=[]
    elif kind=='count': reply.leg_results[0].n_samples=1
    elif kind=='last_index': reply.leg_results[0].first_invalid_sample=0
    elif kind=='contacts': reply.leg_results[0].contacts=[RouteContact()]
    else: reply.leg_results[0].min_distance_m[0]=0.
    assert not geometric_check_response(reply,req,'model').valid


def test_native_check_transport_records_terminal_and_refuses_overlap():
    events=[]; future=Future()
    def send(req):
        future.set_result(response(req))
        return future
    node=NS(create_client=lambda *args:NS(service_is_ready=lambda:True,call_async=send),
            get_logger=lambda:NS(error=lambda value:events.append(value)))
    owner=NativeGeometricPathCheck(node,recorder=lambda kind,value:events.append((kind,value)))
    result=owner.check(snapshot(),ROWS,request_id='check',deadline=time.monotonic()+1.,cancelled=lambda:False)
    assert result.valid and [row[0] for row in events]==['request','response']
    owner.inflight=Future()
    assert owner.check(None,(),request_id='busy',deadline=time.monotonic()+1.,
        cancelled=lambda:False).reason=='GEOMETRIC_CHECK_BACKEND_BUSY'


def test_late_check_terminal_remains_bound_after_caller_expiry():
    events=[]; future=Future(); sent=[]
    node=NS(create_client=lambda *args:NS(service_is_ready=lambda:True,
        call_async=lambda req:(sent.append(req),future)[1]),
        get_logger=lambda:NS(error=lambda value:events.append(value)))
    owner=NativeGeometricPathCheck(node,recorder=lambda kind,value:events.append((kind,value)))
    result=owner.check(snapshot(),ROWS,request_id='expired',deadline=time.monotonic()+.03,
                       cancelled=lambda:False)
    assert not result.complete and result.reason=='CANCELLED_OR_DEADLINE'
    assert [row[0] for row in events]==['request']
    future.set_result(response(sent[0]))
    assert [row[0] for row in events]==['request','response']
    assert events[1][1].request_id=='expired'


def test_cancelled_wait_keeps_native_terminal_evidence():
    events=[]; future=Future(); sent=[]; cancel=threading.Event()
    def send(req):
        sent.append(req)
        cancel.set()
        return future
    node=NS(create_client=lambda *args:NS(service_is_ready=lambda:True,call_async=send),
            get_logger=lambda:NS(error=lambda value:events.append(value)))
    owner=NativeGeometricPathCheck(node,recorder=lambda kind,value:events.append((kind,value)))
    result=owner.check(snapshot(),ROWS,request_id='cancelled',deadline=time.monotonic()+1.,
                       cancelled=cancel.is_set)
    assert result.reason=='CANCELLED_OR_DEADLINE'
    future.set_result(response(sent[0]))
    assert [row[0] for row in events]==['request','response']


@pytest.mark.parametrize('value',[0,9,True,1.5])
def test_repair_count_must_be_finite_bounded_integer(value):
    with pytest.raises(ValueError): BoundedConnectionRepair(None,None,max_repairs=value)


def test_aperture_repair_only_receives_unconstrained_internal_edge_and_preserves_plane(monkeypatch):
    from luggage_planning.joint_operation.aperture import ApertureRouter
    from moveit_msgs.msg import Constraints
    monkeypatch.setattr('luggage_planning.joint_operation.aperture.passage_constraints',
                        lambda *args:Constraints(name='crossing'))
    region=NS(outside_n=-.01,inside_n=.01,proposal_kind='fixture',
              lower_uv=(-1.,-1.),upper_uv=(1.,1.))
    aperture=NS(axes=__import__('numpy').eye(3),coordinates=lambda p:p,
        point=lambda n,uv:(n,*uv),region=lambda *args:region,
        proposals=lambda *args:((0.,0.,0.),))
    def dense(scene,a,b,kwargs):
        n=max(1,math.ceil(max(abs(x-y) for x,y in zip(a,b))/.01))
        rows=[tuple(x+(y-x)*i/n for x,y in zip(a,b)) for i in range(n+1)]
        rows[0],rows[-1]=a,b
        return good(tuple(rows))
    raw=Connector([dense]*3)
    repair_calls=[]
    def repair(scene,a,b,**kwargs):
        repair_calls.append((a,b,kwargs))
        return dense(scene,a,b,kwargs)
    def repair_work(scene,a,b,**kwargs):
        from luggage_planning.joint_operation.native_work import native_work
        return (yield native_work('connection', repair, scene, a, b, **kwargs))
    router=ApertureRouter(aperture,NS(position_tolerance_m=.001),
        NS(refine=lambda scene,target,seed,**kwargs:NS(success=True,complete=True,
            joints=q(target.translation[0]))),raw,max_points=1,max_seeds=1,
        connection_repair=NS(connect=repair,work=repair_work),clock=lambda:0.)
    router._container_tool=lambda scene,joints:Transform((joints[0],0.,0.),(0.,0.,0.,1.))
    router._already_inside=lambda *args:False
    candidate=NS(scenes=NS(carry=snapshot()),predicted_attachment=None,
        world_from_release_tool=Transform((.03,0.,0.),(0.,0.,0.,1.)))
    result=router.connect(candidate,q(-.03),q(.03),request_id='aperture',deadline=100.,
                          cancelled=lambda:False,trace=[])
    assert result.success and len(raw.calls)==3 and len(repair_calls)==1
    assert 'path_constraints' not in repair_calls[0][2]
    assert [call[3].get('path_constraints') is not None for call in raw.calls]==[False,True,True]
    assert result.required_positions==(q(-.011),q(0.),q(.011))
    assert all(row in result.positions for row in result.required_positions)
