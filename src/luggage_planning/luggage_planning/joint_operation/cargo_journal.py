"""Durable geometry publication intents, independent of motion effects.

One current transaction is enough: a successor must bind the previous exact
state. The owning OperationJournal provides atomic replace and fsync. Recovery
may repair a projection; it never finishes an action or clears motion ownership.
"""
import copy
import json
from dataclasses import asdict
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry


def begin(journal, *, authority, previous, source, operation_id, container,
          pickup_id, controller_terminal):
    transaction = dict(schema='cargo-publication-v2', operation_id=operation_id,
        authority=authority.record(), previous=previous.record() if previous else None,
        state_digest=authority.state_digest(), source=asdict(source),
        container_translation=list(container.translation),
        container_quaternion_xyzw=list(container.quaternion_xyzw),
        pickup_id=pickup_id, controller_terminal=bool(controller_terminal),
        stage='intent', outcome='pending')
    transaction=json.loads(json.dumps(transaction))
    current=journal.value.get('cargo_transaction')
    if current and current['state_digest']==transaction['state_digest']:
        # Retry must not change the bound input, source or transform.
        for key in ('authority','previous','source','operation_id','container_translation',
                    'container_quaternion_xyzw','pickup_id'):
            if current[key]!=transaction[key]:raise ValueError('CARGO_JOURNAL_REBOUND')
        return
    if current and current['stage']!='scene_verified':
        raise ValueError('CARGO_PREVIOUS_PUBLICATION_UNRESOLVED')
    if current:
        transaction['prior_transaction']={key:value for key,value in current.items() if key!='prior_transaction'}
    journal.value['cargo_transaction']=transaction
    journal.write(journal.value['active'])


def advance(journal, stage, *, outcome='pending'):
    current=journal.value.get('cargo_transaction')
    if current is None:raise ValueError('CARGO_TRANSACTION_MISSING')
    order={'intent':0,'owner_committed':1,'scene_verified':2}
    if stage not in order or order[stage]<order[current['stage']]:
        raise ValueError('CARGO_TRANSACTION_STAGE_REGRESSION')
    journal.value['cargo_transaction']=dict(current,stage=stage,outcome=outcome)
    journal.write(journal.value['active'])


def reconcile(transaction, *, capture, read_scene, apply_scene, container,
              no_payload, controller_terminal):
    """Callbacks are bounded by the caller. No actuator callback exists here."""
    from moveit_msgs.msg import PlanningScene, CollisionObject
    from luggage_planning.placement_prior.cargo_scene import collision_object, validate_object, AUTHORITY_DB
    from luggage_mapping.source import OperationMapSource, source_lifecycle_progress
    import json
    t=copy.deepcopy(transaction)
    if t.get('schema')!='cargo-publication-v2':raise ValueError('CARGO_JOURNAL_SCHEMA')
    authority=PlacedGeometry.from_record(t['authority'])
    if authority.state_digest()!=t['state_digest']:raise ValueError('CARGO_JOURNAL_DIGEST')
    if list(container.translation)!=t['container_translation'] or list(container.quaternion_xyzw)!=t['container_quaternion_xyzw']:
        raise ValueError('CARGO_RECONCILE_SCENE_TRANSFORM_CHANGED')
    if not (t['controller_terminal'] and controller_terminal and no_payload):
        raise ValueError('CARGO_RECONCILE_PHYSICAL_STATE_UNRESOLVED')
    source=OperationMapSource(**t['source']);observed=capture(source)
    if not source_lifecycle_progress(source, observed.source):
        raise ValueError('CARGO_RECONCILE_SOURCE_CHANGED')
    records=[PlacedGeometry.from_record(json.loads(row)) for row in observed.volume.cargo_geometry_json]
    matching=[row for row in records if row.geometry.object_id==authority.geometry.object_id]
    if len(matching)!=1 or matching[0].state_digest()!=authority.state_digest():
        # Never publish an uncommitted intent or replay an old shrink proof.
        raise ValueError('CARGO_RECONCILE_OWNER_NOT_COMMITTED')
    if authority.geometry.phase=='release_pending':
        raise ValueError('CARGO_RECONCILE_RELEASE_STILL_PENDING')
    expected={row.geometry.object_id:row for row in records}
    if len(expected)!=len(records):raise ValueError('CARGO_RECONCILE_DUPLICATE_AUTHORITY')
    if any(row.geometry.phase not in ('placed_retained','settled') for row in records):
        raise ValueError('CARGO_RECONCILE_RELEASE_STILL_PENDING')
    live=read_scene()
    if live.robot_state.attached_collision_objects:raise ValueError('CARGO_RECONCILE_ATTACHED_PAYLOAD')
    identifiers=[obj.id for obj in live.world.collision_objects]
    if len(set(identifiers))!=len(identifiers):raise ValueError('CARGO_RECONCILE_DUPLICATE_OBJECT')
    if any(obj.type.db==AUTHORITY_DB and obj.id not in expected and obj.id!=t['pickup_id']
           for obj in live.world.collision_objects):
        raise ValueError('CARGO_RECONCILE_UNREGISTERED_OBJECT')
    by_id={obj.id:obj for obj in live.world.collision_objects}
    alias=by_id.get(t['pickup_id'])
    replacements=[]
    for identifier,row in expected.items():
        world=row.transformed('world',container.translation,container.quaternion_xyzw)
        obj=by_id.get(identifier)
        if obj is not None:
            if obj.type.db!=AUTHORITY_DB:raise ValueError('CARGO_RECONCILE_UNOWNED_OBJECT')
            try:
                validate_object(obj,world)
            except ValueError:
                if identifier!=authority.geometry.object_id or t['previous'] is None:raise
                previous=PlacedGeometry.from_record(t['previous']).transformed('world',container.translation,container.quaternion_xyzw)
                validate_object(obj,previous)
            else:
                continue
        replacements.append(collision_object(world))
    if alias is not None:
        if authority.geometry.object_id in by_id or t['previous'] is None:
            raise ValueError('CARGO_RECONCILE_ALIAS_CONFLICT')
        if alias.type.db!=AUTHORITY_DB:raise ValueError('CARGO_RECONCILE_ALIAS_METADATA_MISSING')
        previous=PlacedGeometry.from_record(t['previous'])
        if previous.geometry.phase!='release_pending':raise ValueError('CARGO_RECONCILE_ALIAS_PHASE')
        validate_object(alias,previous.transformed('world',container.translation,container.quaternion_xyzw),alias=t['pickup_id'])
        replacements.append(CollisionObject(id=t['pickup_id'],operation=CollisionObject.REMOVE))
    if replacements:
        diff=PlanningScene(is_diff=True);diff.robot_state.is_diff=True
        diff.world.collision_objects=replacements
        apply_scene(diff)
    # Recheck both representations even for the already-matched/no-write path.
    # A MoveIt restart can restore ALL committed cargo projections, but never a
    # conflicting third-party object or an uncommitted pending release.
    fresh=capture(source)
    if not source_lifecycle_progress(observed.source, fresh.source):
        raise ValueError('CARGO_RECONCILE_SOURCE_CHANGED')
    now=[PlacedGeometry.from_record(json.loads(row)) for row in fresh.volume.cargo_geometry_json]
    if (len(now) != len(expected) or
            {row.geometry.object_id:row.state_digest() for row in now} !=
            {key:row.state_digest() for key,row in expected.items()}):
        raise ValueError('CARGO_RECONCILE_OWNER_CHANGED')
    checked=read_scene()
    final_ids = [obj.id for obj in checked.world.collision_objects]
    if len(final_ids) != len(set(final_ids)):
        raise ValueError('CARGO_RECONCILE_DUPLICATE_OBJECT')
    if any(obj.type.db == AUTHORITY_DB and obj.id not in expected for obj in checked.world.collision_objects):
        raise ValueError('CARGO_RECONCILE_UNREGISTERED_OBJECT')
    if checked.robot_state.attached_collision_objects or any(obj.id==t['pickup_id'] for obj in checked.world.collision_objects):
        raise ValueError('CARGO_RECONCILE_FINAL_STATE_CONFLICT')
    for identifier,row in expected.items():
        objects=[obj for obj in checked.world.collision_objects if obj.id==identifier]
        if len(objects)!=1 or objects[0].type.db!=AUTHORITY_DB:raise ValueError('CARGO_RECONCILE_PROJECTION_MISSING')
        validate_object(objects[0],row.transformed('world',container.translation,container.quaternion_xyzw))
    return 'PROJECTION_REPAIRED' if replacements else 'ALREADY_MATCHED'


def reject_optional(journal, reason):
    """Only explicit owner pre-commit refusals may withdraw an optional intent."""
    current=journal.value['cargo_transaction']
    if current['stage']!='intent' or current['authority']['geometry']['phase']!='settled':
        raise ValueError('CARGO_OPTIONAL_REFUSAL_AFTER_COMMIT')
    prior=current.get('prior_transaction')
    if not prior or prior['stage']!='scene_verified':raise ValueError('CARGO_PRIOR_VERIFIED_TRANSACTION_MISSING')
    journal.value['cargo_transaction']=dict(prior,last_optional_refusal=reason)
    journal.write(journal.value['active'])
