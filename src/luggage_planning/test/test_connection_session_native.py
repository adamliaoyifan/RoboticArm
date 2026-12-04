"""Installed V3 service controls, sharing only the existing native fixture."""
import copy
import json
import time
from types import SimpleNamespace

import pytest
from test_snapshot_joint_path_native import backend, EXECUTABLE, robot_fixture

pytestmark=pytest.mark.skipif(not EXECUTABLE,reason='explicit installed V3 native gate')


@pytest.fixture
def session(backend):
    from luggage_msgs.srv import PlanSnapshotJointPathV3 as Service
    from rclpy.serialization import serialize_message
    import os
    parameters=json.loads(os.environ.get('JOINT_NATIVE_CONNECTOR_PARAMETERS','{}'))
    client=backend.node.create_client(Service,'/joint_operation/plan_connection_v3')
    assert client.wait_for_service(timeout_sec=10.)
    generation=time.monotonic_ns()
    owner='native-v3-'+str(generation)
    deadline=time.monotonic_ns()+60_000_000_000
    calls=[]
    directory=backend.directory/owner
    directory.mkdir()
    closed=[False]

    def request():
        query=Service.Request(operation='SOLVE',session_id=owner,generation=generation,
            deadline_monotonic_ns=deadline,backend=parameters.get('connection_backend','legacy'),
            random_seed=parameters.get('connection_random_seed',1),
            direct_check=parameters.get('connection_direct_check',True),
            reuse_graph=False,max_session_bytes=256*1024,sampling_mode='global',guide_stddev_rad=.35)
        source=backend.request()
        for field in source.get_fields_and_field_types():
            setattr(query,field,getattr(source,field))
        return query

    def call(query):
        index=len(calls)
        query.request_id=f'v3-control-{generation}-{index}'
        (directory/f'{index:03d}_request.cdr').write_bytes(serialize_message(query))
        row=dict(index=index,request_id=query.request_id,operation=query.operation,terminal=False)
        calls.append(row)
        future=client.call_async(query)
        backend.executor.spin_until_future_complete(future,timeout_sec=15.)
        assert future.done(),'missing V3 terminal response'
        response=future.result()
        (directory/f'{index:03d}_response.cdr').write_bytes(serialize_message(response))
        row.update(terminal=True,control_success=response.control_success,success=response.success,
            complete=response.complete,reason=response.reason,session_reason=response.session_reason,
            retained_bytes=response.retained_bytes,retained_paths=response.retained_paths,
            resource_exhausted=response.resource_exhausted,
            diagnostics=json.loads(response.diagnostics_json) if response.diagnostics_json else None)
        return response

    def close():
        response=call(Service.Request(operation='CLOSE',session_id=owner,generation=generation))
        assert response.control_success and response.session_reason=='SESSION_CLOSED'
        assert response.retained_bytes==response.retained_paths==0
        closed[0]=True
        return response

    try:
        yield SimpleNamespace(request=request,call=call,close=close,backend=backend,
            name=parameters.get('connection_backend','legacy'),directory=directory)
    finally:
        if not closed[0]:
            close()
        (directory/'manifest.json').write_text(json.dumps(dict(calls=calls,
            capture_complete=all(row['terminal'] for row in calls)),indent=2)+'\n')
        backend.node.destroy_client(client)


def test_native_session_success_then_bounded_timeout_keeps_prior_experience(session):
    query=session.request();query.reuse_graph=session.name=='lazy_prm'
    first=session.call(query)
    assert first.control_success and first.success and first.complete,first.reason
    assert first.retained_paths==(1 if query.reuse_graph else 0)
    second=copy.deepcopy(query);second.budget_s=1e-9
    timed=session.call(second)
    assert not timed.success and not timed.complete and timed.reason=='DEADLINE'
    assert timed.retained_paths==first.retained_paths
    third=copy.deepcopy(query);third.goal_joints=[.35]+[0.]*5
    result=session.call(third)
    assert result.success and result.complete,result.reason
    detail=json.loads(result.diagnostics_json)
    assert detail['graph_reuse']==(query.reuse_graph and not query.direct_check)
    assert result.checked_states>=len(result.geometric_path.points)


@pytest.mark.parametrize('field',['snapshot_id','scene','payload','acm','constraints','model_sha256'])
def test_native_context_changes_cannot_import_old_context(session,field):
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message,serialize_message
    import hashlib
    query=session.request();query.reuse_graph=session.name=='lazy_prm'
    assert session.call(query).success
    altered=copy.deepcopy(query)
    if field in ('scene','payload','acm'):
        scene=deserialize_message(bytes(altered.scene_cdr),PlanningScene)
        if field=='scene':
            scene.name='different-complete-scene'
        elif field=='payload':
            from geometry_msgs.msg import Pose
            from moveit_msgs.msg import AttachedCollisionObject,CollisionObject
            from shape_msgs.msg import SolidPrimitive
            box=CollisionObject(id='different-load',operation=CollisionObject.ADD)
            box.header.frame_id='suction_contact_frame'
            pose=Pose();pose.orientation.w=1.;pose.position.z=10.
            box.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.1]*3)]
            box.primitive_poses=[pose]
            scene.robot_state.attached_collision_objects=[AttachedCollisionObject(
                link_name='suction_contact_frame',object=box)]
        else:
            scene.allowed_collision_matrix.default_entry_names=['arm1']
            scene.allowed_collision_matrix.default_entry_values=[True]
        raw=serialize_message(scene);altered.scene_cdr=list(raw);altered.scene_sha256=hashlib.sha256(raw).hexdigest()
    elif field=='constraints':
        altered.path_constraints.name='different-constraint-identity'
    else:
        setattr(altered,field,'changed')
    response=session.call(altered)
    assert not json.loads(response.diagnostics_json)['graph_reuse']
    if field=='model_sha256':
        assert not response.success and not response.geometric_path.points
    else:
        assert response.success,response.reason


def test_native_resource_stop_preserves_valid_reply_without_caching_it(session):
    query=session.request();query.reuse_graph=True;query.max_session_bytes=1024
    response=session.call(query)
    if session.name!='lazy_prm':
        assert not response.control_success and not response.success
        return
    assert response.success and response.resource_exhausted and response.retained_paths==0
    assert response.retained_bytes<=1024
    refused=session.call(copy.deepcopy(query))
    assert not refused.success and not refused.complete and refused.reason=='SESSION_RESOURCE_LIMIT'
    assert not refused.geometric_path.points


def test_native_terminal_generation_owner_and_fixed_deadline(session):
    query=session.request()
    assert session.call(query).success
    wrong=copy.deepcopy(query);wrong.session_id='foreign-owner'
    response=session.call(wrong)
    assert not response.control_success and not response.success
    extended=copy.deepcopy(query);extended.deadline_monotonic_ns+=1
    response=session.call(extended)
    assert not response.control_success and not response.success
    if session.name=='lazy_prm':
        changed=copy.deepcopy(query);changed.reuse_graph=True
        response=session.call(changed)
        assert not response.control_success and not response.success
        assert response.session_reason=='CONNECTION_SESSION_REUSE_CONFIGURATION_CHANGED'
    session.close()
    stale=session.call(query)
    assert not stale.control_success and not stale.success
    assert stale.session_reason=='CONNECTION_SESSION_TERMINAL_GENERATION'


def test_native_late_query_has_no_witness_and_never_opens_the_session(session):
    query=session.request();query.deadline_monotonic_ns=1
    response=session.call(query)
    assert not response.control_success and not response.success and not response.geometric_path.points
    assert response.session_reason=='SESSION_DEADLINE' and not response.retained_paths


def test_native_soft_sampler_has_global_support_without_a_path_through_disconnected_regions(session):
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import PositionConstraint
    from shape_msgs.msg import SolidPrimitive
    from luggage_planning.motion.offline_ik import Urdf
    query=session.request();query.sampling_mode='aperture_mixture'
    query.guide_positions_flat=list(query.start_joints)+list(query.goal_joints)
    model=Urdf(robot_fixture()[0]);path=model.path_to('suction_contact_frame')
    constraint=PositionConstraint();constraint.header.frame_id='world'
    constraint.link_name='suction_contact_frame';constraint.weight=1.
    for q in (query.start_joints,query.goal_joints):
        xyz=model.tcp(q,path)[:3,3]
        pose=Pose();pose.orientation.w=1.
        pose.position.x,pose.position.y,pose.position.z=map(float,xyz)
        constraint.constraint_region.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.05]*3))
        constraint.constraint_region.primitive_poses.append(pose)
    query.path_constraints.position_constraints=[constraint]
    response=session.call(query)
    assert not response.success and not response.geometric_path.points
    if session.name=='legacy':
        assert not response.control_success
        return
    detail=json.loads(response.diagnostics_json)
    global_count,guided_count=detail['mixture_global_samples'],detail['mixture_guided_samples']
    assert global_count+guided_count>=100
    assert .35<=global_count/(global_count+guided_count)<=.65
    assert response.reason in ('DEADLINE','NO_CONNECTION','STATE_CHECK_CAP')


def test_native_lazy_graph_selects_checked_old_edges_for_a_new_endpoint(session):
    if session.name!='lazy_prm':
        pytest.skip('compact graph import belongs to LazyPRM')
    import hashlib
    import math
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject,PlanningScene
    from shape_msgs.msg import SolidPrimitive
    from rclpy.serialization import deserialize_message,serialize_message
    query=session.request();query.reuse_graph=True;query.budget_s=5.
    query.start_joints=[-.4]+[0.]*5;query.goal_joints=[.4]+[0.]*5
    scene=deserialize_message(bytes(query.scene_cdr),PlanningScene)
    obstacle=CollisionObject(id='direct-midpoint',operation=CollisionObject.ADD)
    obstacle.header.frame_id='world'
    obstacle.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.04]*3)]
    pose=Pose();pose.position.x=1.2;pose.orientation.w=1.
    obstacle.primitive_poses=[pose];scene.world.collision_objects.append(obstacle)
    raw=serialize_message(scene);query.scene_cdr=list(raw);query.scene_sha256=hashlib.sha256(raw).hexdigest()
    first=session.call(query)
    assert first.success and first.complete,first.reason
    query.goal_joints=[.35]+[0.]*5
    second=session.call(query)
    assert second.success and second.complete,second.reason
    detail=json.loads(second.diagnostics_json)
    assert detail['graph_imported_paths']==1 and detail['graph_imported_edges']>0
    assert detail['solution_reused_edges']>0
    assert detail['graph_import_s']>0 and detail['experience_retention_s']>0
    assert detail['session_context_s']>=0
    assert (detail['context_paths_before'],detail['context_paths_after'])==(1,2)
    assert detail['graph_context_key']==json.loads(first.diagnostics_json)['graph_context_key']
    rows=[tuple(point.positions) for point in second.geometric_path.points]
    assert rows[0]==tuple(query.start_joints) and rows[-1]==tuple(query.goal_joints)
    assert second.checked_states>=len(rows)
    for q in rows:
        x=y=angle=0.
        for value in q:
            x+=.2*math.cos(angle);y+=.2*math.sin(angle);angle+=value
        distance=math.hypot(max(0.,abs(x-1.2)-.02),max(0.,abs(y)-.02))
        assert distance>=.03-1e-9
