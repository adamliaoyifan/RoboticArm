"""Exercise the actual finalize and observation entrypoints with controlled ports."""
import copy
import json
from dataclasses import replace
from types import SimpleNamespace as NS
import pytest
from moveit_msgs.msg import PlanningScene, CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_planning.placement_prior.cargo_scene import collision_object, compose_cargo
from luggage_planning.placement_prior.contracts import Transform
from test_canonical_cargo_geometry import authority


@pytest.mark.parametrize('first_result', [False, 'ack_lost'])
def test_partial_publication_refuses_next_prepare_and_retry_is_idempotent(first_result):
    ports=object.__new__(OperationRuntimePorts)
    item=authority();pending=replace(item,geometry=replace(item.geometry,phase='release_pending',version=2))
    ports.cargo_authority=pending;ports.pending_retained_authority=None
    ports.pickup_id='pickup_box';ports.container=Transform((0.,0.,0.),(0.,0.,0.,1.))
    ports.plan=NS(plan_digest='fixed',identity=NS(observation_id='measured'))
    # Match the production ID derived from plan_digest.
    ports.plan.plan_digest='cargo1'
    pending=replace(pending,geometry=replace(pending.geometry,object_id='joint-operation-placed:cargo1'))
    ports.cargo_authority=pending
    live=PlanningScene()
    live.world.collision_objects=[collision_object(pending.transformed('world',(0.,0.,0.),(0.,0.,0.,1.)),alias='pickup_box')]
    ports.scene=lambda:copy.deepcopy(live)
    ports.last_owned_world=copy.deepcopy(live.world.collision_objects)
    ports.owned_payload=ports.released=True;ports.finalized=False
    ports.original_source=object();ports.deadline=5.;ports.apply_client=object();ports.apply_type=ApplyPlanningScene
    records=[];ports.record=lambda name,data:records.append((name,json.loads(data)))
    published={};calls=[]
    def publish(source,geometry,**kwargs):
        event=kwargs['event_id'];value=json.dumps(geometry.record(),sort_keys=True)
        if event in published:assert published[event]==value
        published[event]=value;calls.append(event)
        return NS(identity=NS(map_revision=10))
    ports.map_port=NS(apply_cargo_geometry=publish)
    effects=[first_result,True]
    def apply(client,request,deadline,stage):
        ok=effects.pop(0)
        if ok:
            for obj in request.scene.world.collision_objects:
                live.world.collision_objects=[old for old in live.world.collision_objects if old.id!=obj.id]
                if obj.operation!=CollisionObject.REMOVE:live.world.collision_objects.append(copy.deepcopy(obj))
        if ok == 'ack_lost':
            raise TimeoutError('FINALIZE_ACK_LOST_AFTER_APPLY')
        return NS(success=ok)
    ports.rpc=NS(call=apply)
    expected = (TimeoutError, 'FINALIZE_ACK_LOST_AFTER_APPLY') if first_result else (ValueError, 'FINALIZE_OWNED_WORLD_REFUSED')
    with pytest.raises(expected[0],match=expected[1]):ports.finalize_world()
    assert not ports.finalized and ports.cargo_authority.geometry.phase=='release_pending'
    volume=NS(cargo_geometry_json=tuple(published.values()))
    if first_result:
        # Both external owners committed; only the caller lost the receipt.
        assert compose_cargo(copy.deepcopy(live),volume,ports.container)
    else:
        with pytest.raises(ValueError,match='PUBLICATION_INCOMPLETE'):
            compose_cargo(copy.deepcopy(live),volume,ports.container)
    ports.finalize_world()
    assert ports.finalized and ports.cargo_authority.geometry.phase=='placed_retained'
    assert len(published)==1 and len(calls)==2
    assert compose_cargo(copy.deepcopy(live),volume,ports.container)
    ports.finalize_world()
    assert len(calls)==2


def test_top_success_with_failed_static_qualification_dispatches_no_more_views(monkeypatch):
    import luggage_planning.joint_operation.runtime_ports as runtime
    import luggage_planning.joint_operation.post_place_explore as explore_module
    monkeypatch.setattr(runtime.time,'monotonic',lambda:1.)
    monkeypatch.setattr(explore_module.time,'monotonic',lambda:1.)
    ports=object.__new__(OperationRuntimePorts)
    ports.released=True;ports.release_stamp_ns=5;ports.deadline=10.;ports.cancelled=lambda:False
    # Real source dataclass is required by retained evidence, not an invented dict.
    from luggage_mapping.source import OperationMapSource
    source=OperationMapSource('scene','hull',1,3,2,11,'a'*64,'ros',1,'b'*64)
    captured=NS(source=source)
    captures=[];ports.capture=lambda **kw:captures.append(1) or captured
    ports.observed_target=lambda snap:(True,1)
    ports.last_release_coverage=dict(matched_columns=1,min_observed_ratio=.6,observed_ratio=1.)
    ports.map_port=NS()
    records=[];ports.record=lambda name,data:records.append((name,json.loads(data)))
    explorer=object.__new__(PostPlaceExplorer);explorer.ports=ports;explorer.max_views=3
    explorer.completion_policy='top_fresh';explorer.record=ports.record
    def forbidden(*args):raise AssertionError('no extra observation motion')
    explorer.move=explorer.camera_geometry=explorer.side_samples=forbidden
    assert ports.adopt_observed_release(10,explore=explorer.observe) is captured
    assert len(captures)==1
    static=next(value for name,value in records if name=='released_geometry_evidence.json')
    assert not static['static_geometry_qualified'] and static['static_geometry_action']=='retain_existing_bound'
    completion=next(value for name,value in records if name=='explore_side_completion.json')
    assert completion['executed_views']==0


@pytest.mark.parametrize('fault', ['shape', 'version', 'metadata', 'map_epoch', 'saved_authority'])
def test_lost_ack_reconciliation_cannot_adopt_changed_transaction(fault):
    from luggage_planning.joint_operation.cargo_transition import reconcile_retained_release
    item = authority()
    pending = replace(item, geometry=replace(item.geometry, phase='release_pending', version=2))
    retained = replace(pending, geometry=pending.geometry.retain_after_release('placed_retained'))
    transform = Transform((0., 0., 0.), (0., 0., 0., 1.))
    world = retained.transformed('world', transform.translation, transform.quaternion_xyzw)
    obj = collision_object(world)
    if fault == 'shape':obj.primitives[0].dimensions[0] += .01
    if fault == 'version':
        other = replace(world, geometry=replace(world.geometry, version=5))
        obj = collision_object(other)
    if fault == 'metadata':obj.type.db = ''
    live = PlanningScene();live.world.collision_objects = [obj]
    calls = []
    def publish(*args, **kwargs):
        calls.append(1)
        raise RuntimeError('APPLY_CARGO_GEOMETRY:EPOCH_MISMATCH')
    ports = NS(pending_retained_authority=retained, cargo_authority=pending,
        released=True, finalized=False, pickup_id='pickup_box', container=transform,
        original_source=object(), plan=NS(plan_digest='fixed'), deadline=5.,
        map_port=NS(apply_cargo_geometry=publish), record=lambda *args:None)
    if fault == 'saved_authority':
        ports.pending_retained_authority=replace(retained,nominal_translation=(10.,0.,0.))
    with pytest.raises((ValueError, RuntimeError)):
        reconcile_retained_release(ports, live)
    assert not ports.finalized and ports.cargo_authority == pending
    assert len(calls) == (1 if fault == 'map_epoch' else 0)


def test_new_sensor_revision_invalidates_optional_shrink_without_another_view(monkeypatch):
    import luggage_planning.joint_operation.settled_geometry as qualifier
    import luggage_planning.joint_operation.cargo_transition as publication
    ports=object.__new__(OperationRuntimePorts)
    previous=authority()
    candidate=replace(previous,geometry=replace(previous.geometry,phase='settled',version=4,
        previous_digest=previous.geometry.digest(),qualification_id='independent-proof'))
    result=qualifier.SettledGeometryResult(candidate,True,'QUALIFIED',{'proof':'already checked'})
    monkeypatch.setattr(qualifier,'qualify_settled_geometry',lambda *args,**kwargs:result)
    def changed_revision(*args):
        raise RuntimeError('APPLY_CARGO_GEOMETRY:SETTLED_PROOF_MAP_REVISION_CHANGED')
    monkeypatch.setattr(publication,'publish_settled_release',changed_revision)
    ports.cargo_authority=previous;ports.settled_spatial_model=object()
    observed=NS(source=object());ports.release_top_gate_source=observed.source
    ports.deadline=100.;ports.cancelled=lambda:False
    records=[];ports.record=lambda name,data:records.append((name,json.loads(data)))
    def forbidden():raise AssertionError('qualification cannot ask for another observation')
    ports.capture=forbidden
    actual=ports.qualify_settled(observed,object())
    assert not actual.qualified and actual.authority==previous
    assert ports.cargo_authority==previous
    assert actual.reason=='SETTLED_PROOF_MAP_REVISION_CHANGED'
    assert records[-1][1]['qualified'] is False
