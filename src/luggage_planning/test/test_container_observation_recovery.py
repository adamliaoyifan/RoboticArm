"""Qualified needs, measured ROI gain and one task allowance; no live motion."""
from dataclasses import asdict, replace
import json
from types import SimpleNamespace as NS
import pytest

from luggage_mapping.snapshot import MapVolume
from luggage_mapping.source import OperationMapSource
from luggage_planning.joint_operation.container_observation import (
    ContainerObservationNeed, ContainerObservationRecovery, RecoveryAllowance, needs_from_attempt)


def volume(states=(0,1,1,1), **changes):
    source = OperationMapSource(scene_revision='scene', geometry_hash='hull', epoch='1',
        map_revision=1, observed_revision=1, last_integrated_stamp_ns=10,
        config_digest='a'*64, clock_domain='ros', validity_generation=1, content_sha256='b'*64)
    return MapVolume(replace(source, **changes), .1, (0.,0.,.53), (2,2,1), bytes(states), (True,)*4)


def need():
    v = volume()
    return ContainerObservationNeed.create(request_id='request', observation_id='domain',
        candidate_id='candidate', geometry_digest='c'*64, source=asdict(v.source), keys=((0,0,0),),
        resolution_m=v.resolution_m, origin_container=v.origin_container, dimensions_xyz=v.dimensions_xyz)


def attempt(*, success=False, needs=True):
    return NS(request=NS(request_id='request'), detection='old-detection', domain=NS(domain_sha256='domain',instance_id='box'),
        response=NS(success=success, reason='SEARCH_INCOMPLETE', trace_json=json.dumps(
            [('container_observation_needs',[need().record()])] if needs else [])))


def fixture(*, after=None, changed_box=False, guard=False, deadline=10., cap=2):
    before = volume()
    after = after or volume((1,1,1,1),map_revision=2, observed_revision=2,last_integrated_stamp_ns=20)
    captures = iter((before,after))
    events=[]
    def capture(limit):
        events.append(('capture', limit))
        v=next(captures)
        return NS(volume=v,source=v.source)
    def view(*args):
        events.append(('view',args[-1]))
        if guard:raise RuntimeError('GUARD_REFUSED')
    fresh_domain=NS(domain_sha256='fresh',instance_id='other' if changed_box else 'box')
    def prepare(detected,domain,limit):
        events.append(('prepare',detected,domain.domain_sha256,limit))
        return attempt(success=True,needs=False)
    ports=NS(capture=capture,view=view,return_pick=lambda limit:events.append(('return',limit)),
        observe=lambda limit:('fresh-detection',fresh_domain),prepare=prepare)
    allowance=RecoveryAllowance('task',deadline,cap)
    policy=ContainerObservationRecovery(ports,allowance,max_views=2,record=lambda row:events.append(('record',row)),clock=lambda:0.)
    return policy,allowance,events


@pytest.mark.parametrize('state',[1,2])
def test_actual_unknown_resolution_reprepares_fresh_input(state):
    policy,allowance,events=fixture(after=volume((state,1,1,1),map_revision=2,observed_revision=2,last_integrated_stamp_ns=20))
    assert policy.run(attempt(),task_id='task',may_have_payload=False).response.success
    assert allowance.used==2
    assert events[-1]==('prepare','fresh-detection','fresh',10.)
    assert next(e[1]['gained_keys'] for e in events if e[0]=='record')==1
    # Occupied discovery authorizes re-evaluation only, never a forged plan.
    assert all(e[1].get('observation_is_admission') is False for e in events if e[0]=='record')


def test_unrelated_map_update_is_no_gain_and_no_reprepare():
    policy,allowance,events=fixture(after=volume((0,2,1,1),map_revision=2,observed_revision=2,last_integrated_stamp_ns=20))
    with pytest.raises(RuntimeError,match='ROI_NO_GAIN'):
        policy.run(attempt(),task_id='task',may_have_payload=False)
    assert allowance.used==2 and len([e for e in events if e[0]=='view'])==1
    assert events[-1][0]=='return' and not any(e[0]=='prepare' for e in events)


@pytest.mark.parametrize('changes',[{'epoch':'2'},{'config_digest':'d'*64},{'verified_empty_sha256':'d'*64}])
def test_changed_authority_refuses(changes):
    with pytest.raises(ValueError,match='SOURCE_CHANGED'):
        need().gain(volume(),volume((1,1,1,1),**changes))


def test_guard_refusal_does_not_try_next_view():
    policy,allowance,events=fixture(guard=True)
    with pytest.raises(RuntimeError,match='GUARD_REFUSED'):
        policy.run(attempt(),task_id='task',may_have_payload=False)
    assert allowance.used==2 and [e[0] for e in events]==['capture','view']


@pytest.mark.parametrize('payload,task',[(True,'task'),(False,'another-task')])
def test_only_same_empty_task_can_move(payload,task):
    policy,allowance,events=fixture()
    with pytest.raises(RuntimeError,match='SAME_EMPTY_TASK'):
        policy.run(attempt(),task_id=task,may_have_payload=payload)
    assert allowance.used==0 and not any(e[0]=='view' for e in events)


@pytest.mark.parametrize('deadline,cap',[(0.,2),(10.,0),(10.,1)])
def test_deadline_or_round_trip_motion_cap_prevents_dispatch(deadline,cap):
    policy,allowance,events=fixture(deadline=deadline,cap=cap)
    initial=attempt()
    assert policy.run(initial,task_id='task',may_have_payload=False) is initial
    assert events==[]


def test_changed_box_never_uses_old_acquisition():
    policy,_,events=fixture(changed_box=True)
    with pytest.raises(RuntimeError,match='BOX_CHANGED'):
        policy.run(attempt(),task_id='task',may_have_payload=False)
    assert not any(e[0]=='prepare' for e in events)


def test_plain_search_incomplete_has_no_motion_and_need_digest_is_bound():
    policy,_,events=fixture()
    initial=attempt(needs=False)
    assert policy.run(initial,task_id='task',may_have_payload=False) is initial and events==[]
    raw=need().record();raw['candidate_id']='different'
    with pytest.raises(ValueError,match='DIGEST_MISMATCH'):
        ContainerObservationNeed.from_record(raw)


def test_nested_recovery_cannot_renew_allowance():
    allowance=RecoveryAllowance('task',5.,3)
    allowance.reserve('task',1.,may_have_payload=False,motions=2)
    allowance.reserve('task',2.,may_have_payload=False)
    with pytest.raises(RuntimeError,match='ALLOWANCE_EXHAUSTED'):
        allowance.reserve('task',3.,may_have_payload=False)
    with pytest.raises(RuntimeError,match='ALLOWANCE_EXHAUSTED'):
        RecoveryAllowance('task',5.,3).reserve('task',5.,may_have_payload=False)
