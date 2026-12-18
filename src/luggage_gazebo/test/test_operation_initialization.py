"""Behavioral qualification controls; no simulator or synthetic free-space."""
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from luggage_sim_runtime.operation_initialization import begin_initialization, finish_initialization, InitializationContext


def host(*, state='BUILDING', declaration='', backend='observer', policy='observed-only'):
    events=[]
    validity=NS(state=state, epoch=1, generation=2, observed_revision=0, last_integrated_stamp_ns=0)
    def capture(**kwargs):
        events.append(('capture',kwargs))
        return NS(source=NS(initialization_id=declaration, epoch='1', validity_generation=2))
    result=NS(args=NS(map_initialization=policy), map_backend=backend,
        folder=Path('/evidence/run'), launch=dict(scene_revision='scene',
            resolved=dict(operation_prepare_budget_s=30.)),
        stage=lambda name,fn:fn(),map_port=NS(capture=capture),
        map_session=NS(validity=lambda **kwargs:validity,
            initialize_empty=lambda *args:events.append(('initialize',args))))
    return result,validity,events


def test_unknown_start_preserves_owner_and_requires_observation():
    probe,validity,events=host()
    epoch=begin_initialization(probe)
    assert epoch.epoch==1 and epoch.snapshot is None and events==[]
    with pytest.raises(RuntimeError,match='INSUFFICIENT_OBSERVATION'):
        finish_initialization(probe,epoch)
    assert events==[]
    validity.state='VALID';validity.observed_revision=1;validity.last_integrated_stamp_ns=123
    finish_initialization(probe,epoch)
    assert [event[0] for event in events]==['capture']
    assert events[0][1]['expected_epoch']==1
    assert events[0][1]['require_latest'] is False


def test_existing_declaration_refused_before_any_initialization():
    probe,_,events=host(state='VALID',declaration='prior-empty')
    with pytest.raises(RuntimeError,match='EXISTING_DECLARATION'):
        begin_initialization(probe)
    assert [event[0] for event in events]==['capture']


def test_grid_g_is_not_silently_left_waiting_for_declaration():
    probe,_,events=host(backend='grid_g')
    with pytest.raises(ValueError,match='REQUIRES_OBSERVER'):
        begin_initialization(probe)
    assert events==[]


def test_epoch_change_refused_without_capture_or_reset():
    probe,validity,events=host()
    epoch=begin_initialization(probe)
    validity.epoch=2
    with pytest.raises(RuntimeError,match='EPOCH_CHANGED'):
        finish_initialization(probe,epoch)
    assert events==[]


def test_declaration_appearing_during_views_is_refused():
    probe,validity,events=host(declaration='concurrent-empty')
    epoch=begin_initialization(probe)
    validity.state='VALID';validity.observed_revision=1;validity.last_integrated_stamp_ns=123
    with pytest.raises(RuntimeError,match='EXISTING_DECLARATION'):
        finish_initialization(probe,epoch)


def test_legacy_policy_retains_single_explicit_declaration():
    probe,_,events=host(policy='declared-empty')
    epoch=begin_initialization(probe)
    finish_initialization(probe,epoch)
    assert events==[('initialize',('initial-empty-run','explicit_operator_start'))]


def test_continuous_content_updates_do_not_require_quiescent_map():
    probe, validity, events = host(state='VALID')
    validity.observed_revision = 383
    validity.last_integrated_stamp_ns = 41118000000
    capture = probe.map_port.capture
    def advance(**kwargs):
        assert kwargs['require_latest'] is False
        result = capture(**kwargs)
        validity.observed_revision += 7
        validity.last_integrated_stamp_ns += 382000000
        return result
    probe.map_port.capture = advance
    finish_initialization(probe, InitializationContext(1))
    assert len(events) == 1


@pytest.mark.parametrize('change,reason', [
    ({'epoch': 2}, 'EPOCH_CHANGED'),
    ({'generation': 3}, 'VALIDITY_CHANGED'),
    ({'state': 'BUILDING'}, 'OWNER_NO_LONGER_VALID'),
])
def test_lifecycle_change_during_capture_still_refuses(change, reason):
    probe, validity, events = host(state='VALID')
    validity.observed_revision = 1
    validity.last_integrated_stamp_ns = 123
    capture = probe.map_port.capture
    def invalidate(**kwargs):
        result = capture(**kwargs)
        for key, value in change.items(): setattr(validity, key, value)
        return result
    probe.map_port.capture = invalidate
    with pytest.raises(RuntimeError, match=reason):
        finish_initialization(probe, InitializationContext(1))
    assert len(events) == 1


def test_capture_and_lifecycle_probe_share_one_deadline():
    probe, validity, events = host(state='VALID')
    validity.observed_revision = 1
    validity.last_integrated_stamp_ns = 123
    deadlines = []
    def current(**kwargs):
        if 'deadline' in kwargs: deadlines.append(kwargs['deadline'])
        return validity
    probe.map_session.validity = current
    finish_initialization(probe, InitializationContext(1))
    assert deadlines == [events[0][1]['deadline']]


def test_valid_pre_view_capture_is_retained_without_another_rpc():
    from dataclasses import FrozenInstanceError
    probe, validity, events = host(state='VALID')
    context = begin_initialization(probe)
    assert context.epoch == 1 and context.snapshot.source.epoch == '1'
    assert len(events) == 1
    with pytest.raises(FrozenInstanceError):
        context.epoch = 2
