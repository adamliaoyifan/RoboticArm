"""Behavioral qualification controls; no simulator or synthetic free-space."""
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from luggage_gazebo.operation_initialization import begin_initialization, finish_initialization


def host(*, state='BUILDING', declaration='', backend='observer', policy='observed-only'):
    events=[]
    validity=NS(state=state, epoch=1, observed_revision=0, last_integrated_stamp_ns=0)
    def capture(**kwargs):
        events.append(('capture',kwargs))
        return NS(source=NS(initialization_id=declaration))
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
    assert epoch==1 and events==[]
    with pytest.raises(RuntimeError,match='INSUFFICIENT_OBSERVATION'):
        finish_initialization(probe,epoch)
    assert events==[]
    validity.state='VALID';validity.observed_revision=1;validity.last_integrated_stamp_ns=123
    finish_initialization(probe,epoch)
    assert [event[0] for event in events]==['capture']
    assert events[0][1]['expected_epoch']==1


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
