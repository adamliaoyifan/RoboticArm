"""Ownership, complete-state identity and crash-boundary controls."""
import copy
import json
from dataclasses import replace
from types import SimpleNamespace as NS
import pytest
from moveit_msgs.msg import PlanningScene, CollisionObject
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry, carried_geometry
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
from luggage_mapping.source import OperationMapSource
from luggage_planning.joint_operation.runtime import OperationJournal
from luggage_planning.joint_operation.cargo_journal import begin, advance, reconcile
from luggage_planning.placement_prior.cargo_scene import collision_object, validate_object
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.motion.scene_write_scope import require_scene_scope

OP='a'*64
CONTAINER=Transform((0.,0.,0.),(0.,0.,0.,1.))


def states():
    attachment=freeze_geometry((.2,.2,.2),(0.,0.,-.1),(0.,0.,0.,1.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    g=carried_geometry(attachment,object_id='joint-operation-placed:'+OP,measurement_id='m1')
    pending=PlacedGeometry(g.retain_after_release('release_pending'),'container_link',(.2,.1,.65),(0.,0.,0.,1.))
    return pending,replace(pending,geometry=pending.geometry.retain_after_release('placed_retained'))


def fixture(tmp_path,stage='owner_committed'):
    pending,retained=states()
    journal=OperationJournal(str(tmp_path/'operation.json'),capacity=4)
    journal.write(dict(plan_digest=OP,stage='COMPLETE',may_have_payload=False,motion_owned=False))
    source=OperationMapSource('scene','hull',1,3,2,11,'b'*64,'ros',1,'c'*64)
    begin(journal,authority=retained,previous=pending,source=source,operation_id=OP,
          container=CONTAINER,pickup_id='pickup_box',controller_terminal=True)
    if stage!='intent':advance(journal,stage)
    live=PlanningScene()
    live.world.collision_objects=[collision_object(pending.transformed('world',*tuple((CONTAINER.translation,CONTAINER.quaternion_xyzw))),alias='pickup_box')]
    observed=NS(source=source,volume=NS(cargo_geometry_json=(json.dumps(retained.record()),)))
    calls=[]
    def apply(diff):
        require_scene_scope(diff,allowed_world={'pickup_box',retained.geometry.object_id})
        calls.append(copy.deepcopy(diff))
        ids={obj.id:obj for obj in live.world.collision_objects}
        for obj in diff.world.collision_objects:
            if obj.operation==obj.REMOVE:ids.pop(obj.id,None)
            else:ids[obj.id]=copy.deepcopy(obj)
        live.world.collision_objects=list(ids.values())
    options=dict(capture=lambda source:observed,read_scene=lambda:copy.deepcopy(live),apply_scene=apply,
                 container=CONTAINER,no_payload=True,controller_terminal=True)
    return journal,retained,live,observed,calls,options


def test_state_digest_includes_pose_and_frame():
    pending,_=states()
    changed=replace(pending,nominal_translation=(.3,.1,.65))
    assert changed.geometry.digest()==pending.geometry.digest()
    assert changed.state_digest()!=pending.state_digest()
    assert pending.transformed('world',(0.,0.,0.),(0.,0.,0.,1.)).state_digest()!=pending.state_digest()
    assert PlacedGeometry.from_record(json.loads(pending.state_json())).state_digest()==pending.state_digest()


@pytest.mark.parametrize('stage',['intent','owner_committed','scene_verified'])
def test_restart_reconciles_committed_state_without_actuator_effects(tmp_path,stage):
    journal,state,live,observed,calls,options=fixture(tmp_path,stage)
    if stage=='scene_verified':
        live.world.collision_objects=[collision_object(state.transformed('world',(0.,0.,0.),(0.,0.,0.,1.)))]
    before_active=copy.deepcopy(journal.value['active'])
    restored=OperationJournal(str(journal.path),capacity=4)
    result=reconcile(restored.value['cargo_transaction'],**options)
    assert result==('ALREADY_MATCHED' if stage=='scene_verified' else 'PROJECTION_REPAIRED')
    assert len(calls)==(0 if stage=='scene_verified' else 1)
    advance(restored,'scene_verified',outcome=result)
    assert restored.value['active']==before_active
    assert restored.value['used']==[]
    assert reconcile(restored.value['cargo_transaction'],**options)=='ALREADY_MATCHED'
    assert len(calls)==(0 if stage=='scene_verified' else 1)


@pytest.mark.parametrize('fault',['owner_absent','owner_previous','epoch','digest','transform','load','controller','unowned','alias_conflict'])
def test_restart_conflicts_block_without_mutation(tmp_path,fault):
    journal,state,live,observed,calls,options=fixture(tmp_path)
    transaction=copy.deepcopy(journal.value['cargo_transaction'])
    if fault=='owner_absent':observed.volume.cargo_geometry_json=()
    elif fault=='owner_previous':observed.volume.cargo_geometry_json=(json.dumps(states()[0].record()),)
    elif fault=='epoch':observed.source=replace(observed.source,epoch=2)
    elif fault=='digest':transaction['state_digest']='f'*64
    elif fault=='transform':options['container']=Transform((1.,0.,0.),(0.,0.,0.,1.))
    elif fault=='load':options['no_payload']=False
    elif fault=='controller':options['controller_terminal']=False
    elif fault=='unowned':
        obj=collision_object(state.transformed('world',(0.,0.,0.),(0.,0.,0.,1.)));obj.type.db='external'
        live.world.collision_objects=[obj]
    elif fault=='alias_conflict':live.world.collision_objects.append(collision_object(state.transformed('world',(0.,0.,0.),(0.,0.,0.,1.))))
    with pytest.raises(ValueError):reconcile(transaction,**options)
    assert calls==[]


def test_lost_scene_reply_after_apply_reconciles_without_rewrite(tmp_path):
    journal,state,live,observed,calls,options=fixture(tmp_path)
    apply=options['apply_scene']
    def lost(diff):apply(diff);raise TimeoutError('applied then reply lost')
    options['apply_scene']=lost
    with pytest.raises(TimeoutError):reconcile(journal.value['cargo_transaction'],**options)
    restored=OperationJournal(str(journal.path),capacity=4)
    options['apply_scene']=lambda diff:pytest.fail('must not write matching scene')
    assert reconcile(restored.value['cargo_transaction'],**options)=='ALREADY_MATCHED'
    assert len(calls)==1


def test_journal_refuses_finish_before_scene_verification(tmp_path):
    journal,*_=fixture(tmp_path)
    with pytest.raises(ValueError,match='TRANSACTION_UNRESOLVED'):journal.finish(NS(),100)
    assert journal.value['active'] is not None


@pytest.mark.parametrize('fault',['id','attached','duplicate','full','acm','joint','octomap'])
def test_scene_scope_rejects_cross_owner_changes(fault):
    scene=PlanningScene(is_diff=True);scene.robot_state.is_diff=True
    scene.world.collision_objects=[CollisionObject(id='mine')]
    require_scene_scope(scene,allowed_world={'mine'})
    if fault=='id':scene.world.collision_objects[0].id='someone-elses-cargo'
    elif fault=='attached':
        from moveit_msgs.msg import AttachedCollisionObject
        scene.robot_state.attached_collision_objects=[AttachedCollisionObject(object=CollisionObject(id='other'))]
    elif fault=='duplicate':scene.world.collision_objects.append(CollisionObject(id='mine'))
    elif fault=='full':scene.is_diff=False
    elif fault=='acm':scene.allowed_collision_matrix.entry_names=['other']
    elif fault=='joint':scene.robot_state.joint_state.name=['joint1']
    else:scene.world.octomap.octomap.data=[1]
    with pytest.raises(ValueError):require_scene_scope(scene,allowed_world={'mine'})


def test_payload_diff_cannot_change_unowned_acm():
    from moveit_msgs.msg import AllowedCollisionEntry
    from luggage_planning.motion.scene_write_scope import require_acm_scope
    before=PlanningScene().allowed_collision_matrix
    before.entry_names=['robot_link','other_cargo']
    before.entry_values=[AllowedCollisionEntry(enabled=[False,False]),AllowedCollisionEntry(enabled=[False,False])]
    after=copy.deepcopy(before);after.entry_values[0].enabled[1]=True
    with pytest.raises(ValueError,match='ACM_OUTSIDE_OWNERSHIP'):require_acm_scope(before,after,{'pickup_box'})


def test_optional_refusal_restores_prior_verified_transaction(tmp_path):
    from luggage_planning.joint_operation.cargo_journal import reject_optional
    journal,retained,live,observed,calls,options=fixture(tmp_path,'scene_verified')
    settled=replace(retained,geometry=replace(retained.geometry,phase='settled',version=4,
        previous_digest=retained.geometry.digest(),qualification_id='d'*64))
    begin(journal,authority=settled,previous=retained,source=observed.source,operation_id=OP,
        container=CONTAINER,pickup_id='pickup_box',controller_terminal=True)
    reject_optional(journal,'CARGO_OWNER_FREE_EVIDENCE_MISSING')
    restored=OperationJournal(str(journal.path),capacity=4)
    assert restored.value['cargo_transaction']['state_digest']==retained.state_digest()
    assert restored.value['cargo_transaction']['stage']=='scene_verified'
    assert restored.value['cargo_transaction']['last_optional_refusal']=='CARGO_OWNER_FREE_EVIDENCE_MISSING'


def test_moveit_restart_restores_other_committed_boxes_from_same_owner(tmp_path):
    journal,state,live,observed,calls,options=fixture(tmp_path)
    other=replace(state,geometry=replace(state.geometry,object_id='joint-operation-placed:'+'b'*64),nominal_translation=(-.2,.1,.65))
    observed.volume.cargo_geometry_json+=(json.dumps(other.record()),)
    live.world.collision_objects=[]
    def apply_all(diff):
        require_scene_scope(diff,allowed_world={state.geometry.object_id,other.geometry.object_id})
        calls.append(diff);live.world.collision_objects=copy.deepcopy(diff.world.collision_objects)
    options['apply_scene']=apply_all
    assert reconcile(journal.value['cargo_transaction'],**options)=='PROJECTION_REPAIRED'
    assert len(live.world.collision_objects)==2 and len(calls)==1


def test_already_matching_scene_still_checks_owner_again(tmp_path):
    journal,state,live,observed,calls,options=fixture(tmp_path)
    live.world.collision_objects=[collision_object(state.transformed('world',(0.,0.,0.),(0.,0.,0.,1.)))]
    reads=[]
    def capture(source):
        reads.append(1)
        return observed if len(reads)==1 else NS(source=observed.source,volume=NS(cargo_geometry_json=()))
    options['capture']=capture
    with pytest.raises(ValueError,match='OWNER_CHANGED'):reconcile(journal.value['cargo_transaction'],**options)
    assert calls==[]


@pytest.mark.parametrize('fault', ['generation', 'rewind', 'duplicate_map', 'extra_scene'])
def test_restart_rejects_drift_between_matching_reads(tmp_path, fault):
    journal, state, live, observed, calls, options = fixture(tmp_path)
    obj = collision_object(state.transformed('world', (0., 0., 0.), (0., 0., 0., 1.)))
    live.world.collision_objects = [obj]
    fresh, checked = copy.deepcopy(observed), copy.deepcopy(live)
    if fault == 'generation':
        fresh.source = replace(fresh.source, validity_generation=2)
    elif fault == 'rewind':
        fresh.source = replace(fresh.source, observed_revision=1)
    elif fault == 'duplicate_map':
        fresh.volume.cargo_geometry_json *= 2
    else:
        stale = copy.deepcopy(obj)
        stale.id = 'foreign-cargo'
        checked.world.collision_objects.append(stale)
    reads, scenes = iter([observed, fresh]), iter([live, checked])
    options.update(capture=lambda _: next(reads), read_scene=lambda: next(scenes))
    with pytest.raises(ValueError, match='CARGO_RECONCILE_'):
        reconcile(journal.value['cargo_transaction'], **options)
    assert calls == []
