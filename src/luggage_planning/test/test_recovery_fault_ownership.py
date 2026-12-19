"""Duplicate receipts, missing feeder and restart must not discharge responsibility."""
from copy import deepcopy

import pytest
from moveit_msgs.msg import CollisionObject

from luggage_planning.joint_operation.runtime import JointOperationRuntime, OperationJournal
from test_held_recovery_v2 import case


@pytest.mark.parametrize('available', [True, False])
def test_receipt_replay_and_changed_digest_have_no_effects(case, available):
    c = case
    c.p.skip_box.feeder.service_is_ready = lambda: available
    result = c.run()
    assert result.success == available and result.receipt_id
    assert result.recovery_receipt_id == 'returned' and result.empty_confirmed
    before = list(c.effects)
    assert c.run() == result
    c.goal.failed_plan_digest = 'd'*64
    changed = c.run()
    assert changed.reason == 'RECOVERY_REQUEST_ID_REBOUND' and not changed.success
    assert before == c.effects and before.count('feeder_remove') == int(available)


def test_missing_feeder_preserves_moveit_owner_through_poll_and_shutdown(case):
    c = case
    c.p.skip_box.feeder.service_is_ready = lambda: False
    c.scene.world.collision_objects = [CollisionObject(id='pickup_box')]
    result = c.run()
    assert not result.success and result.disposition == 'RETURNED_AWAITING_REMOVAL'
    assert result.motion_terminal and result.empty_confirmed and not result.pickup_clear_confirmed
    assert not result.removal_receipt_id and result.retained_responsibility
    JointOperationRuntime.poll_terminal(c.p)
    JointOperationRuntime.shutdown(c.p)
    assert c.p.session is not None and c.p.owner.begin('next') is None
    assert [obj.id for obj in c.scene.world.collision_objects] == ['pickup_box']
    assert 'feeder_remove' not in c.effects and 'skip_clear_pickup_scene' not in c.effects
    assert c.p.journal.value['active']['stage'] == result.disposition


def test_unexpected_restart_preserves_reconciliation_and_blocks_new_request(case):
    c = case
    c.p.skip_box.feeder.service_is_ready = lambda: False
    result = c.run()
    before = list(c.effects)
    active = deepcopy(c.p.journal.value['active'])
    c.p.journal = OperationJournal(c.p.journal.path, capacity=16)
    c.p._restored_unresolved = True
    assert c.run() == result
    c.goal.request_id = 'different'
    assert c.run().reason == 'RESTORED_OWNERSHIP_REQUIRES_RECONCILIATION'
    assert c.effects == before and c.p.journal.value['active'] == active


@pytest.mark.parametrize('damage', ['pending_motion', 'rpc', 'readonly', 'held_motion_lock'])
def test_no_takeover_of_unresolved_owner(case, damage):
    c = case
    if damage == 'pending_motion':
        c.p.pending_motion_command = object()
    if damage == 'rpc':
        c.base.rpc.unresolved = lambda: True
    if damage == 'readonly':
        c.base.readonly_unresolved = lambda: True
    if damage == 'held_motion_lock':
        c.p.owner.motion_lock.acquire()
    original = c.p.session.request_key
    assert not c.run().success and c.p.session.request_key is original
    assert c.p.owner.begin('next') is None and not c.effects


@pytest.mark.parametrize('field', ['arrival_id', 'removed_box_id', 'receipt_id', 'pickup_clear_confirmed'])
def test_unbound_removal_receipt_cannot_clear_scene(case, field):
    c = case
    rpc = c.base.rpc.call
    def misbound(*args):
        response = rpc(*args)
        setattr(response, field, False if field == 'pickup_clear_confirmed' else '')
        return response
    c.base.rpc.call = misbound
    result = c.run()
    assert result.disposition == 'FAULT' and result.retained_responsibility
    assert not result.pickup_clear_confirmed and c.p.owner.begin('next') is None
    assert 'skip_clear_pickup_scene' not in c.effects


def test_capture_failure_after_return_keeps_empty_arrival_blocked(case):
    c = case
    c.p.skip_box.feeder.service_is_ready = lambda: False
    def fail(name, value):
        if name == 'recover_held_payload_v2_result':
            raise OSError('capture full')
    c.p.record = fail
    assert not c.run().success
    assert not c.p.machine.may_have_payload
    JointOperationRuntime.poll_terminal(c.p)
    assert c.p.owner.begin('next') is None
    assert not c.run().success
    assert c.effects.count('release') == 1 and 'feeder_remove' not in c.effects
