"""Release transactions across O and MoveIt, owned by the existing operation.

O publishes a blocking pending version first. Finalization publishes a retained
version, then the matching MoveIt object; the next preparation refuses either
incomplete combination. A retry uses the same event and exact geometry record.
"""
from dataclasses import replace
import json
from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry
from luggage_planning.placement_prior.cargo_scene import collision_object, validate_object


# These are receiver pre-commit outcomes. Transport ambiguity is never included.
OPTIONAL_PROOF_REFUSALS=frozenset(('SETTLED_PROOF_MAP_REVISION_CHANGED',
    'CARGO_OWNER_FREE_EVIDENCE_MISSING','CARGO_OWNER_SPATIAL_POLICY_UNSUPPORTED',
    'CARGO_OWNER_SPATIAL_BOUND_MISMATCH','CARGO_REMOVED_SLAB_NOT_PROVEN_FREE',
    'CARGO_REMOVED_SLAB_OUTSIDE_MAP','CARGO_PROOF_RESOURCE_LIMIT'))


def _publish(ports, authority, previous, *, source=None, proof=None):
    source=ports.original_source if source is None else source
    journal=getattr(ports,'cargo_journal',None)
    if journal is not None:
        from .cargo_journal import begin, advance
        begin(journal,authority=authority,previous=previous,source=source,
            operation_id=ports.plan.plan_digest,container=ports.container,pickup_id=ports.pickup_id,
            controller_terminal=ports.controller_terminal())
    options=dict(event_id=ports.plan.plan_digest+':'+authority.geometry.phase,
        expected_previous_digest=previous.state_digest() if previous else '',deadline=ports.deadline)
    if proof is not None:options['shrink_proof']=proof
    try:
        response = ports.map_port.apply_cargo_geometry(source,authority,**options)
    except RuntimeError as error:
        reason=str(error).removeprefix('APPLY_CARGO_GEOMETRY:')
        if authority.geometry.phase=='settled' and reason in OPTIONAL_PROOF_REFUSALS and journal is not None:
            from .cargo_journal import reject_optional
            reject_optional(journal,reason)
        raise
    if journal is not None:
        if journal.value['cargo_transaction']['stage']=='intent':
            advance(journal,'owner_committed')
    ports.record('cargo_geometry_transition.json', json.dumps(dict(
        authority=authority.record(),state_digest=authority.state_digest(),map_revision=response.identity.map_revision,
        phase=authority.geometry.phase,event_id=ports.plan.plan_digest+':'+authority.geometry.phase),
        sort_keys=True,allow_nan=False).encode())


def verify_publication(ports, authority, *, alias=None):
    live=ports.scene()
    objects=[obj for obj in live.world.collision_objects if obj.id==(alias or authority.geometry.object_id)]
    if live.robot_state.attached_collision_objects or len(objects)!=1:
        raise ValueError('CARGO_PUBLICATION_NOT_VERIFIED')
    world=authority.transformed('world',ports.container.translation,ports.container.quaternion_xyzw)
    from luggage_planning.placement_prior.cargo_scene import AUTHORITY_DB
    if objects[0].type.db!=AUTHORITY_DB:raise ValueError('CARGO_PUBLICATION_METADATA_MISSING')
    validate_object(objects[0],world,alias=alias)
    journal=getattr(ports,'cargo_journal',None)
    if journal is not None:
        from .cargo_journal import advance
        advance(journal,'scene_verified',outcome='matched')


def publish_pending_release(ports):
    geometry = carried_geometry(ports.geometry,
        object_id='joint-operation-placed:'+ports.plan.plan_digest,
        measurement_id=ports.plan.identity.observation_id).retain_after_release('release_pending')
    target = ports.container.inverse().compose(ports.released_target)
    authority = PlacedGeometry(geometry, 'container_link', target.translation, target.quaternion_xyzw)
    ports.cargo_authority = authority
    _publish(ports, authority, None)
    # One compact receipt for the actual attachment, after the blocking map
    # publication. Never regenerate this ledger during candidate/cache lookup.
    from luggage_description.payload_geometry.envelope_accounting import envelope_accounting
    ports.record('cargo_envelope_accounting.json', json.dumps(
        envelope_accounting(ports.geometry, authority), sort_keys=True, allow_nan=False).encode())


def publish_retained_release(ports):
    pending = ports.cargo_authority
    retained = replace(pending, geometry=pending.geometry.retain_after_release('placed_retained'))
    world = retained.transformed('world', ports.container.translation, ports.container.quaternion_xyzw)
    # Actual released box must still match the pending envelope before publish.
    # Metadata will advance only after the O CAS succeeds.
    pending_world = pending.transformed('world', ports.container.translation, ports.container.quaternion_xyzw)
    validate_object(ports.last_owned_world[0], pending_world, alias=ports.pickup_id)
    _publish(ports, retained, pending)
    ports.pending_retained_authority = retained
    return collision_object(world)


def reconcile_retained_release(ports, live):
    """Recognize an exact committed transaction after a lost MoveIt reply.

    Confined to the current operation's saved pending authority: never adopt
    arbitrary objects or clear persistent ownership. Repeating the O event
    checks epoch and rejects a superseded version before acknowledging success.
    """
    retained = getattr(ports, 'pending_retained_authority', None)
    if retained is None or not ports.released:
        return False
    if any(obj.id == ports.pickup_id for obj in live.world.collision_objects):
        return False
    if live.robot_state.attached_collision_objects:
        raise ValueError('CANNOT_RECONCILE_ATTACHED_PAYLOAD')
    pending = ports.cargo_authority
    expected = replace(pending, geometry=pending.geometry.retain_after_release('placed_retained'))
    if retained != expected:
        raise ValueError('RETAINED_TRANSACTION_AUTHORITY_CHANGED')
    objects = [obj for obj in live.world.collision_objects if obj.id == retained.geometry.object_id]
    if len(objects) != 1:
        return False
    from luggage_planning.placement_prior.cargo_scene import AUTHORITY_DB
    if objects[0].type.db != AUTHORITY_DB:
        raise ValueError('RETAINED_TRANSACTION_VERSION_MISSING')
    world = retained.transformed('world', ports.container.translation, ports.container.quaternion_xyzw)
    validate_object(objects[0], world)
    _publish(ports, retained, pending)
    ports.cargo_authority = retained
    verify_publication(ports,retained)
    ports.finalized = True
    ports.record('cargo_geometry_reconciled.json', json.dumps(dict(
        reason='EXACT_RETAINED_TRANSACTION_ALREADY_COMMITTED', authority=retained.record()),
        sort_keys=True, allow_nan=False).encode())
    return True


def publish_settled_release(ports, authority, source, proof):
    """Only a fully checked read-only proof may request this version change."""
    from moveit_msgs.msg import PlanningScene
    if not ports.finalized or ports.cargo_authority.geometry.phase != 'placed_retained':
        raise ValueError('SETTLED_PUBLICATION_REQUIRES_FINALIZED_RELEASE')
    live=ports.scene()
    if live.robot_state.attached_collision_objects:
        raise ValueError('SETTLED_PUBLICATION_WITH_ATTACHED_PAYLOAD')
    previous=ports.cargo_authority
    objects=[obj for obj in live.world.collision_objects if obj.id==previous.geometry.object_id]
    if len(objects)!=1:raise ValueError('SETTLED_WORLD_OBJECT_MISSING')
    old_world=previous.transformed('world',ports.container.translation,ports.container.quaternion_xyzw)
    validate_object(objects[0],old_world)
    _publish(ports,authority,previous,source=source,proof=proof)
    new_world=authority.transformed('world',ports.container.translation,ports.container.quaternion_xyzw)
    diff=PlanningScene(is_diff=True);diff.robot_state.is_diff=True
    diff.world.collision_objects=[collision_object(new_world)]
    from luggage_planning.motion.scene_write_scope import require_scene_scope
    require_scene_scope(diff,allowed_world={authority.geometry.object_id})
    if not ports.rpc.call(ports.apply_client,ports.apply_type.Request(scene=diff),
            ports.deadline,'publish_settled_world').success:
        raise ValueError('SETTLED_WORLD_PUBLICATION_INCOMPLETE')
    verify_publication(ports,authority)
    ports.cargo_authority=authority
