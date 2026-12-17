from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
from threading import Barrier, Event
from time import monotonic_ns

import pytest

from fixture import CONFIRMED, Fixture, capture, click, confirm
from luggage_msgs.msg import StudyEvidence, StudyResult
from luggage_msgs.srv import ConfirmStudyFace, SelectStudyFace


@pytest.fixture
def f(request):
    fixture = Fixture()
    yield fixture
    with Path('cases.jsonl').open('a') as file:
        print(json.dumps(dict(case=request.node.name, calls=fixture.calls,
                              state=fixture.session.read().state, ns=monotonic_ns())), file=file)


def test_transitions_and_replay(f):
    s = f.session
    assert s.read().state == 'WAITING'
    assert s.confirm(ConfirmStudyFace.Request()).diagnostic == 'WAITING'
    view = s.begin()
    assert view.state == 'SELECTABLE'
    early = ConfirmStudyFace.Request(session_id=view.session_id, version=view.version)
    actual = s.confirm(early).diagnostic
    with Path('cases.jsonl').open('a') as file:
        print(json.dumps(dict(case='early-confirm', expected='INVALID_CONFIRMATION', actual=actual,
                              state=view.state, version=view.version, calls=list(f.calls))), file=file)
    assert actual == 'INVALID_CONFIRMATION'
    selected = s.select(click(view, *f.xy))
    assert selected.view.state == 'SELECTED'
    request = confirm(selected)
    wrong = confirm(selected, 'other')
    wrong.confirmation_id = 'guessed'
    assert s.confirm(wrong).diagnostic == 'INVALID_CONFIRMATION'
    assert s.confirm(confirm(selected, ' ')).diagnostic == 'INVALID_CONFIRMATION'
    selected.view.selected.face_id = 'forged'
    view.evidence.generation += 1
    assert s.read().selected.face_id == '3'
    assert not f.calls

    def check(state):
        assert s.read().state == state
        assert s.confirm(wrong).diagnostic == 'CONFLICT'
        assert s.select(click(s.read(), *f.xy)).diagnostic == 'CLOSED'

    def fresh(*args):
        check('RECAPTURING')
        return capture(*args)

    def solve():
        check('SOLVING')
        return StudyResult(diagnostic='COUNTED')

    f.capture, f.solve = fresh, solve
    response = s.confirm(request)
    assert response.diagnostic == 'COMPLETED'
    assert f.sent.selected.face_id == '3'
    assert f.sent.evidence.generation == 3
    assert f.sent.suction.observation_id != f.sent.evidence.initial_observation_id
    check('REVIEWED')
    response.result.diagnostic = 'mutated'
    replay = s.confirm(request)
    assert (replay.diagnostic, replay.result.diagnostic) == ('REPLAY', 'COUNTED')
    assert f.calls == ['capture', 'prepare']


@pytest.mark.parametrize('case', ['cancel', 'reconnect', 'loss', 'expiry', 'restart', 'reselect'])
def test_revoke(f, case):
    s = f.session
    old = confirm(f.select())
    if case == 'cancel':
        s.invalidate()
    elif case == 'reconnect':
        s.begin()
    elif case == 'loss':
        f.box = None
    elif case == 'expiry':
        f.now = 10**9
    elif case == 'restart':
        s = Fixture().session
        s.begin()
    else:
        s.select(click(s.read(), *f.xy))
    assert s.confirm(old).diagnostic in ('WAITING', 'STALE_VIEW', 'EXPIRED', 'LOST')
    assert not f.calls


@pytest.mark.parametrize('x,y,reason', [(-1, 0, 'OUT_OF_BOUNDS'), (149, 0, 'OUT_OF_BOUNDS'),
                                        (0, 197, 'OUT_OF_BOUNDS'), (0, 0, 'UNMEASURED'),
                                        (1, 0, 'OVERLAP')])
def test_hits(f, x, y, reason):
    f.box.measured.clear()
    f.box.measured.update(a=b'\0\1\1'+bytes(149*197-3), b=b'\0\1'+bytes(149*197-2))
    s = f.session
    old = confirm(s.select(click(s.begin(), 2, 0)))
    result = s.select(click(s.read(), x, y))
    assert (result.diagnostic, result.confirmation_id) == (reason, '')
    assert s.confirm(old).diagnostic == 'STALE_VIEW'
    assert not f.calls


def test_injection(f):
    assert f.session.select(object()).diagnostic == 'INVALID_SELECTION'
    assert f.session.confirm(object()).diagnostic == 'INVALID_CONFIRMATION'
    assert not f.calls
    for service in (SelectStudyFace, ConfirmStudyFace):
        for key in ('face_id', 'pose', 'slots', 'threshold', 'execute'):
            with pytest.raises((AttributeError, AssertionError)):
                service.Request(**{key: 'forged'})


@pytest.mark.parametrize('key', list(StudyEvidence.get_fields_and_field_types()) +
                         ['origin', 'resolution', 'shape', 'geometry_hash', 'mask', 'face_id'])
def test_identity(f, key):
    req = confirm(f.select())
    e = f.box.evidence
    if key == 'world_from_container':
        e.world_from_container.translation.x += .01
    elif key == 'start_joints':
        e.start_joints[0] = 1.
    elif key == 'origin':
        e.grid.origin.y += .01
    elif key == 'shape':
        e.grid.shape[1] += 1
    elif key == 'geometry_hash':
        e.grid.geometry_hash = 'other'
    elif key == 'resolution':
        e.grid.resolution += .01
    elif key == 'grid':
        e.grid.frame_id = 'other'
    elif key == 'mask':
        f.box.measured['3'] = f.box.measured['1']
    elif key == 'face_id':
        f.box.measured['other'] = f.box.measured.pop('3')
    else:
        value = getattr(e, key)
        setattr(e, key, value + ('x' if isinstance(value, str) else 1))
    assert f.session.confirm(req).diagnostic == 'EVIDENCE_CHANGED'
    assert not f.calls


@pytest.mark.parametrize('case', ['old', 'old_joints', 'domain', 'binding', 'lost',
                                  'cancel', 'expired', 'reconnect', 'drift'])
def test_recheck_capture(f, case):
    def recapture(*args):
        fresh = capture(*args)
        if case == 'old':
            fresh.detection.header.stamp.nanosec = 0
        elif case == 'old_joints':
            fresh = replace(fresh, robot_state_stamp_ns=CONFIRMED)
        elif case == 'domain':
            fresh.domain.domain_sha256 = f.box.evidence.initial_domain_sha256
        elif case == 'binding':
            fresh.suction.request_id = 'another'
        elif case == 'lost':
            f.box = None
        elif case == 'cancel':
            f.session.invalidate()
        elif case == 'expired':
            f.now = 10**9
        elif case == 'reconnect':
            f.session.begin()
        else:
            f.box.evidence.restored_revision += 1
        return fresh

    f.capture = recapture
    req = confirm(f.select())
    answer = f.session.confirm(req)
    assert answer.diagnostic in ('STALE_CAPTURE', 'LOST', 'EXPIRED', 'INVALIDATED',
                                 'REUSED_OBSERVATION', 'EVIDENCE_CHANGED',
                                 'frozen observation binding digest mismatch')
    assert f.session.confirm(req).diagnostic in ('WAITING', 'STALE_VIEW')
    assert f.calls == ['capture']


def test_cancel_during_prepare(f):
    def cancel():
        f.session.begin()
        return StudyResult(diagnostic='STALE')

    f.solve = cancel
    reply = f.session.confirm(confirm(f.select()))
    assert reply.diagnostic == 'INVALIDATED' and not reply.result.diagnostic
    assert f.session.read().state == 'SELECTABLE'


@pytest.mark.parametrize('same', [True, False])
def test_race(f, same):
    n = 20 if same else 2
    start, finished = Barrier(n), Event()
    selected = f.select()
    requests = [confirm(selected, 'same' if same else str(i)) for i in range(n)]

    def send(i):
        start.wait(timeout=10)
        sent = monotonic_ns()
        result = f.session.confirm(deepcopy(requests[i]))
        return dict(page=i, request=requests[i].request_id, start_ns=sent,
                    end_ns=monotonic_ns(), outcome=result.diagnostic)

    def blocked(*args):
        assert finished.wait(10)
        return capture(*args)

    f.capture = blocked
    with ThreadPoolExecutor(n) as pool:
        futures = [pool.submit(send, i) for i in range(n)]
        from concurrent.futures import as_completed
        ordered = []
        for future in as_completed(futures, timeout=12):
            ordered.append(future.result())
            if len(ordered) == n-1:
                finished.set()
    with Path('transitions.jsonl').open('a') as file:
        for row in ordered:
            print(json.dumps(row), file=file)
    assert [r['outcome'] for r in ordered] == [
        'IN_PROGRESS' if same else 'CONFLICT']*(n-1) + ['COMPLETED']
    assert f.calls == ['capture', 'prepare']


@pytest.mark.parametrize('where', ['capture', 'prepare'])
def test_adapter_failure(f, where):
    def fail(*args):
        raise ValueError('private detail')

    if where == 'capture':
        f.capture = fail
    else:
        f.solve = fail
    req = confirm(f.select())
    assert f.session.confirm(req).diagnostic == where.upper() + '_FAILED'
    assert f.session.confirm(req).diagnostic == 'WAITING'
    assert f.calls == (['capture'] if where == 'capture' else ['capture', 'prepare'])


@pytest.mark.parametrize('field', ['initial_stamp_ns', 'start_state_stamp_ns'])
def test_clock_before_start(f, field):
    setattr(f.box.evidence, field, CONFIRMED+2)
    request = confirm(f.select())
    assert f.session.confirm(request).diagnostic == 'INVALID_CLOCK'
    assert f.session.confirm(request).diagnostic == 'WAITING'
    assert f.calls == []


def test_robot_sample_must_advance(f):
    from luggage_planning.deploy.study_evidence import prepare_request
    selected = f.select()
    fresh = capture('request', CONFIRMED, 0)
    selected.view.evidence.start_state_stamp_ns = fresh.robot_state_stamp_ns
    with pytest.raises(ValueError, match='STALE_CAPTURE'):
        prepare_request(selected.view, 'request', CONFIRMED, fresh)
    f.box.evidence.start_state_stamp_ns = CONFIRMED
    assert f.session.confirm(confirm(f.select())).diagnostic == 'COMPLETED'
    assert f.calls == ['capture', 'prepare']


@pytest.mark.parametrize('key,value', [
    ('source_revision', 0), ('restored_revision', 0), ('restored_epoch', '0'),
    ('operator_id', ' '), ('initial_observation_id', ''), ('instance_id', ''),
    ('generation', 0), ('initial_stamp_ns', 0), ('start_state_stamp_ns', 0),
    ('grid.geometry_hash', 'not-a-hash'), ('grid.frame_id', ' '),
    ('world_from_container.rotation.w', 2.), ('world_from_container.translation.x', float('nan')),
] + [(name, 'z'*64) for name in StudyEvidence.get_fields_and_field_types()
     if name.endswith('_sha256')])
def test_invalid_freeze(f, key, value):
    target = f.box.evidence
    *path, field = key.split('.')
    for part in path:
        target = getattr(target, part)
    setattr(target, field, value)
    with pytest.raises(ValueError):
        f.session.begin()
    assert f.session.read().state == 'WAITING'
    assert f.calls == []
