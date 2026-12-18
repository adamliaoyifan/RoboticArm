"""Fault injection at the PR09c evidence boundary."""
import json

import numpy as np
import pytest

from luggage_newton.session import Session
from luggage_newton.vacuum import RigidState, check_switch
from newton_release_check import momentum, read, receipts


ARRIVAL = dict(model_name='carryon_42_1', generation=1)


def test_missing_controller_ack():
    with pytest.raises(ValueError, match='missing service receipt'):
        receipts('cycle', dict(receipts=[]), [{}, {}], ARRIVAL)


@pytest.mark.parametrize('change', [
    dict(phase='HELD', mask='held', held_candidates=0),
    dict(held_candidates=0), dict(mask='held'),
    dict(arrival=dict(ARRIVAL, generation=2)),
    dict(arrival=dict(ARRIVAL, model_name='other')),
])
def test_late_carry_or_wrong_box(tmp_path, change):
    session = Session('A', 42, 10000000)
    state = dict(session.packet('state', 1), phase='RELEASED', mask='empty', arrival=ARRIVAL)
    state.update(change)
    (tmp_path/'steps.jsonl').write_text(json.dumps(state)+'\n')
    (tmp_path/'contacts.bin').touch()
    with pytest.raises(ValueError, match='ownership step 1'):
        read(tmp_path, session, {}, ARRIVAL, 'cycle', 0, 0, None, None)


def test_reset_release_velocity_rejected_even_if_both_samples_are_changed():
    tcp = RigidState(np.zeros(3), np.array([0., 0., 0., 1.]), np.array([.5, 0., 0.]),
                     np.array([0., 0., 1.]))
    prior = dict(pose=[1., 0., 0., 0., 0., 0., 1.], twist=[.5, 1., 0., 0., 0., 1.], held=True)
    state = dict(seq=20, phase='HELD', arrival=ARRIVAL, pose=prior['pose'], twist=prior['twist'])
    event = dict(seq=20, operation='release', arrival=ARRIVAL, prior=prior, before=prior,
                 after=dict(prior, held=False))
    check_switch(state, tcp, event)
    assert momentum(dict(mass_kg=8., inertia_kg_m2=[1., 1., 2.]), prior) == dict(
        linear_Ns=[4., 8., 0.], angular_Nms=[0., 0., 10.])
    state['twist'][:] = [0.]*6
    with pytest.raises(ValueError, match='rigid velocity'):
        check_switch(state, tcp, event)
