"""Controlled-clock replay ownership, request identity and cleanup checks."""
from types import SimpleNamespace

import pytest
from luggage_msgs.srv import PlanSnapshotJointPathV2, PlanSnapshotJointPathV3

from connection_replay_session import ReplaySession


def fixture(tmp_path):
    records, retained, controls, clock = [], [], [], [1000]
    def call(client,query,budget):
        controls.append(query)
        return PlanSnapshotJointPathV3.Response(session_id=query.session_id,generation=query.generation,
            control_success=True,session_reason='SESSION_CLOSED'),.003
    session=ReplaySession(service=PlanSnapshotJointPathV3,client=object(),call=call,
        retain=lambda path,raw:retained.append((path,raw)),directory=tmp_path,
        backend='lazy_prm',seed=3,direct_check=False,reuse_graph=True,records=records,
        clock_ns=lambda:clock[0])
    query=PlanSnapshotJointPathV2.Request(request_id='original-native-id',snapshot_id='frozen',budget_s=5.)
    item=dict(run='/original/run',owner_request_id='prepare-1',owner_budget_s=20.,input_identity='key')
    return SimpleNamespace(session=session,query=query,item=item,records=records,retained=retained,
                           controls=controls,clock=clock)


def test_replay_subqueries_cannot_renew_absolute_deadline_or_rename_native_identity(tmp_path):
    f=fixture(tmp_path);first=f.session.envelope(f.query,f.item)
    f.clock[0]+=5_000_000_000
    other=f.session.envelope(f.query,dict(f.item,owner_budget_s=100.))
    assert first.deadline_monotonic_ns==other.deadline_monotonic_ns==20_000_001_000
    assert first.request_id==other.request_id=='original-native-id'
    assert first.generation==other.generation==1000
    assert not f.controls
    f.session.finish();f.session.finish()
    assert len(f.controls)==1 and len(f.retained)==2
    assert f.records[-1]['reason']=='SESSION_CLOSED' and f.records[-1]['terminal']
    with pytest.raises(ValueError,match='REOPEN_COMPLETED_OWNER'):
        f.session.envelope(f.query,f.item)


def test_new_original_owner_requires_cleanup_and_new_fixed_deadline(tmp_path):
    f=fixture(tmp_path);first=f.session.envelope(f.query,f.item)
    f.clock[0]+=10_000_000_000
    second=f.session.envelope(f.query,dict(f.item,owner_request_id='prepare-2'))
    assert len(f.controls)==1 and first.generation<second.generation
    assert first.session_id!=second.session_id
    assert second.deadline_monotonic_ns==30_000_001_000
    f.session.finish()


def test_missing_original_owner_is_never_guessed_from_a_native_query_id(tmp_path):
    f=fixture(tmp_path)
    with pytest.raises(ValueError,match='RECORDED_REQUEST_OWNER_REQUIRED'):
        f.session.envelope(f.query,dict(f.item,owner_request_id=None))
    derived=dict(f.item,owner_request_id=None,derivation=dict(
        kind='DERIVED_MOVEGROUP_JOINT_CENTER_BENCHMARK',source_goal='/original/goal-1.cdr'))
    wire=f.session.envelope(f.query,derived)
    assert wire.deadline_monotonic_ns==5_000_001_000
    f.session.finish()


def test_identical_inputs_in_separate_original_return_calls_have_separate_owners(tmp_path):
    f=fixture(tmp_path)
    first_item=dict(f.item,owner_request_id=None,derivation=dict(
        kind='DERIVED_MOVEGROUP_JOINT_CENTER_BENCHMARK',source_goal='/original/goal-1.cdr'))
    first=f.session.envelope(f.query,first_item)
    f.clock[0]+=6_000_000_000  # Previous standalone allowance has expired.
    second_item=dict(first_item,derivation=dict(first_item['derivation'],source_goal='/original/goal-2.cdr'))
    second=f.session.envelope(f.query,second_item)
    assert first.session_id!=second.session_id and len(f.controls)==1
    assert first.deadline_monotonic_ns==5_000_001_000
    assert second.deadline_monotonic_ns==11_000_001_000
    f.clock[0]+=1_000_000_000
    repeated=f.session.envelope(f.query,second_item)
    assert repeated.session_id==second.session_id
    assert repeated.deadline_monotonic_ns==second.deadline_monotonic_ns
    assert first.request_id==second.request_id==repeated.request_id=='original-native-id'
    f.session.finish()
    with pytest.raises(ValueError,match='REOPEN_COMPLETED_OWNER'):
        f.session.envelope(f.query,first_item)


def test_derived_return_without_original_call_source_is_refused(tmp_path):
    f=fixture(tmp_path)
    with pytest.raises(ValueError,match='DERIVED_RETURN_ORIGINAL_CALL_SOURCE_REQUIRED'):
        f.session.envelope(f.query,dict(f.item,owner_request_id=None,derivation=dict(
            kind='DERIVED_MOVEGROUP_JOINT_CENTER_BENCHMARK')))


def test_foreign_control_ack_does_not_release_the_owner(tmp_path):
    f=fixture(tmp_path);f.session.envelope(f.query,f.item)
    def wrong(client,query,budget):
        return PlanSnapshotJointPathV3.Response(session_id='foreign',generation=query.generation,
            control_success=True,session_reason='SESSION_CLOSED'),.003
    f.session.call=wrong
    with pytest.raises(RuntimeError,match='CLOSE_UNCONFIRMED'):
        f.session.finish()
    assert f.session.owner is not None
