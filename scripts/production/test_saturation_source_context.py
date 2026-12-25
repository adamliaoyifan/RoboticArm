from luggage_msgs.srv import CheckPreparedOperationV3, RetainSuctionObservationV2
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import pytest

from chain_records import decode_cdr
from test_saturation_scene import execution
from test_saturation_source_lease import journal


@pytest.fixture
def carry(journal, execution):
    scenes, edit = journal
    rows = execution.scenes.rows
    scenes.rows = [(name, dict(row)) for name, row in (
        rows[:50] + [rows[212], rows[308]] + rows[357:378] + rows[459:494] + rows[544:655] + [rows[740]]
        + rows[788:801] + [rows[962]] + rows[1001:1010])]
    return scenes, edit


@pytest.mark.parametrize('number', [3, 87, 360, 370, 373, 547, 593, 595, 611, 613, 627, 645])
def test_every_prepared_owner_must_approve(carry, execution, number):
    scenes, edit = carry
    if number == 87:
        scenes.rows[50:50] = execution.scenes.rows[50:117]
    edit(number, CheckPreparedOperationV3.Response, lambda msg: setattr(msg, 'current', False))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_CONTEXT'):
        scenes.validate_sources()


@pytest.mark.parametrize('number', [7, 10, 366, 549, 597, 615, 629, 647])
def test_each_retention_binds_the_original_observation(carry, number):
    scenes, edit = carry
    edit(number, RetainSuctionObservationV2.Response, lambda msg: setattr(msg.binding, 'retention_id', 'other'))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_CONTEXT'):
        scenes.validate_sources()


@pytest.mark.parametrize('number', [2, 6, 9, 359, 365, 369, 372, 592, 594, 610, 612, 626])
def test_missing_owner_exchange_cannot_borrow_another(carry, number):
    scenes, _ = carry
    scenes.rows = [(n, r) for n, r in scenes.rows if int(r['file'][:5]) not in (number, number+1)]
    with pytest.raises(ValueError):
        scenes.validate_sources()


def test_prepared_request_must_match_issued_plan(carry):
    scenes, edit = carry
    edit(592, CheckPreparedOperationV3.Request, lambda msg: setattr(msg.plan, 'plan_digest', 'a'*64))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_CONTEXT'):
        scenes.validate_sources()


@pytest.mark.parametrize('field,value', [('original_acquisition_stamp_ns', 0), ('renews_acquisition', True),
                                         ('max_retained_age_ns', 0), ('initial_admission_max_age_ns', 0)])
def test_retention_cannot_renew_or_change_origin(carry, field, value):
    scenes, edit = carry
    edit(8, None, lambda obj: obj.update({field: value}))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_SCOPE'):
        scenes.validate_sources()


@pytest.mark.parametrize('during_native', [False, True])
def test_native_world_change_can_recapture_with_new_owner_checks(carry, execution, during_native):
    scenes, edit = carry
    original = execution.scenes.rows
    end = 114 if during_native else 98
    reason = ('CERTIFICATE_OR_SOURCE_CHANGED_DURING_REVALIDATION' if during_native
              else 'CERTIFICATE_OR_SOURCE_NOT_CURRENT')
    scenes.rows[50:50] = original[50:end+1] + original[115:117] + original[129:194]
    edit(end-1, GetPlanningScene.Response, lambda msg: setattr(msg.scene, 'name', 'updated'))
    edit(end, None, lambda obj: obj.update(world_equal=False))
    edit(115, None, lambda obj: obj.update(accepted=False, native_validation_id='', reason=reason))
    edit(116, None, lambda obj: obj.update(accepted=False, retryable_source_change=True, reason=reason))
    scenes.validate_sources()


@pytest.mark.parametrize('number', [359, 372, 592, 596, 626])
def test_extra_approved_pairs_cannot_be_inserted(carry, number):
    scenes, _ = carry
    rows = scenes.rows
    i = next(i for i, (_, row) in enumerate(rows) if int(row['file'][:5]) == number)
    t = rows[i-1][1]['written_monotonic_ns']
    rows[i:i] = [(name, dict(row, monotonic_ns=t+j*2+1, written_monotonic_ns=t+j*2+2))
                 for j, (name, row) in enumerate(rows[i:i+2])]
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_CONTEXT'):
        scenes.validate_sources()


def test_async_release_between_duplicate_owner_checks(carry):
    scenes, _ = carry
    rows = scenes.rows
    index = next(i for i, (_, r) in enumerate(rows) if r['file'].startswith('00594_'))
    ack = rows.pop(scenes._prior('observer_release_response', index))
    t = rows[index-2][1]['written_monotonic_ns']
    ack[1].update(monotonic_ns=t+1, written_monotonic_ns=t+2)
    rows.insert(index-1, ack)
    scenes.validate_sources()


@pytest.mark.parametrize('number', [375, 376, 555, 590, 603, 621, 635, 653])
def test_carry_requires_the_raw_attachment_at_every_read_and_write(carry, number):
    scenes, edit = carry
    schema = ApplyPlanningScene.Request if number == 376 else GetPlanningScene.Response
    edit(number, schema, lambda msg: msg.scene.robot_state.attached_collision_objects.clear())
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_PAYLOAD'):
        scenes.validate_sources()


@pytest.mark.parametrize('fault', ['missing', 'id', 'link', 'touch', 'size', 'pose', 'extra', 'duplicate', 'operation'])
def test_consistently_forged_carry_scenes_do_not_establish_geometry(carry, fault):
    scenes, edit = carry

    def mutate(msg):
        attachments = msg.scene.robot_state.attached_collision_objects
        item, = attachments
        if fault == 'missing':
            attachments.clear()
        elif fault == 'id':
            item.object.id = 'another'
        elif fault == 'link':
            item.link_name = 'world'
        elif fault == 'touch':
            item.touch_links.append('base_link')
        elif fault == 'size':
            item.object.primitives[0].dimensions[1] *= .5
        elif fault == 'pose':
            item.object.pose.position.y += .001
        elif fault == 'extra':
            attachments.append(item)
        elif fault == 'duplicate':
            msg.scene.world.collision_objects.append(item.object)
        else:
            item.object.operation = item.object.REMOVE

    for i in (590, 603, 621, 635, 653):
        edit(i, GetPlanningScene.Response, mutate)
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_PAYLOAD'):
        scenes.validate_sources()


@pytest.mark.parametrize('number', [44, 47, 796, 800, 1002, 1009])
def test_no_attachment_at_pick_release_or_finalization(carry, execution, number):
    scenes, edit = carry
    load = decode_cdr(execution.scenes._read(590), GetPlanningScene.Response).scene.robot_state
    edit(number, GetPlanningScene.Response, lambda msg: setattr(
        msg.scene.robot_state, 'attached_collision_objects', load.attached_collision_objects))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_PAYLOAD'):
        scenes.validate_sources()


@pytest.mark.parametrize('number', [48, 797, 800, 1002, 1006, 1009])
def test_world_payload_matches_the_phase_geometry(carry, number):
    scenes, edit = carry
    schema = ApplyPlanningScene.Request if number in (48, 797, 1006) else GetPlanningScene.Response
    def move(msg):
        item, = (o for o in msg.scene.world.collision_objects if o.operation == o.ADD
                 and o.id in (scenes.pickup, 'joint-operation-placed:' + scenes.plan.plan_digest))
        item.pose.position.x += .001

    edit(number, schema, move)
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_PAYLOAD'):
        scenes.validate_sources()


@pytest.mark.parametrize('number', [49, 377, 798, 1007])
def test_payload_changes_require_moveit_acknowledgement(carry, number):
    scenes, edit = carry
    edit(number, ApplyPlanningScene.Response, lambda msg: setattr(msg, 'success', False))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_CONTEXT'):
        scenes.validate_sources()


def test_vacuum_attachment_precedes_the_measured_carry_update(carry, execution):
    scenes, edit = carry
    measured = decode_cdr(execution.scenes._read(590), GetPlanningScene.Response).scene.robot_state
    edit(375, GetPlanningScene.Response, lambda msg: setattr(
        msg.scene.robot_state, 'attached_collision_objects', measured.attached_collision_objects))
    with pytest.raises(ValueError, match='CONTROLLER_SOURCE_PAYLOAD'):
        scenes.validate_sources()
