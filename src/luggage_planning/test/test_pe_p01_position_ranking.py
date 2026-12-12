"""Native orders and identities sampled through next_batch on d762121a."""
from dataclasses import FrozenInstanceError

import pytest

from position_ranking_fixture import CONFIGURATIONS, SIZES, bindings, drain, fixture, policy_for, prepare


IDENTITIES = {
    ('batched', 'legacy'): 'b3023de564fdc597618e31c315ec08f2a617bc7deabb6dfcd0ef9b99e7731c28',
    ('batched', 'priority'): '3687534b66b4fe006f4c5db5262815eae9bdb1b0b6ec58f21262aacaea8bd73b',
    ('canonical', 'legacy'): 'adb8c789aa895f6fda65c79fc8e45d5d1e051ed1c947f6dc051e31bf3f09d4b3',
    ('canonical', 'priority'): 'd243e2b422944c00aa9e25a6ca1a3521636456d95804cd3dc9fdc15bf3565ad2',
}
ORDER = {
    'legacy': [6, 4, 5, 2, 0, 1, 14, 12, 13, 10, 8, 9, 16, 7, 3, 15, 11],
    'priority': [2, 0, 1, 6, 4, 5, 10, 8, 9, 14, 12, 13, 16, 3, 7, 11, 15],
}


def expected(policy, count):
    return [[f'{i:02}-a', f'{i:02}-b'] for i in ORDER[policy] if i < count]


@pytest.mark.parametrize('mode,policy', CONFIGURATIONS)
@pytest.mark.parametrize('count', SIZES)
def test_native_position_and_grasp_order(mode, policy, count):
    assert policy_for(mode, policy).configuration.identity == IDENTITIES[mode, policy]
    source, _ = fixture(mode, policy, count)
    batches = drain(source)
    assert [p for b in batches for p in b['dispatched']] == expected(policy, count)
    assert source.done and source.admitted_count == 2 * count
    assert [len(b['pending']) for b in batches] == [max(count - i * 8, 0)
                                                     for i in range(1, len(batches) + 1)]


@pytest.mark.parametrize('mode,policy', CONFIGURATIONS)
def test_full_window_swap_changes_native_comparison_and_preserves_grasps(mode, policy):
    windows = []

    def swap(window):
        windows.append(window)
        with pytest.raises(FrozenInstanceError):
            window.positions[0].order = 99
        ids = window.native_order
        return (ids[1], ids[0], *ids[2:]) if window.batch_index == 1 else ids

    source, _ = fixture(mode, policy, 16, position_ranker=swap)
    actual = [p for b in drain(source) for p in b['dispatched']]
    baseline = expected(policy, 16)
    assert actual != baseline
    assert actual == [baseline[1], baseline[0], *baseline[2:]]
    assert [len(w.positions) for w in windows] == [16, 8]
    assert windows[0].native_order[8:] == windows[1].native_order
    assert windows[0].window_sha256 != windows[1].window_sha256


def test_yield_then_later_grasp_keeps_position_identity_and_time_spent():
    windows = []

    def keep(window):
        windows.append(window)
        return window.native_order

    source, _ = fixture('batched', 'legacy', 1, rows=[None, *bindings(1)], visit_items=1,
                        position_ranker=keep)
    assert not source.next_batch() and not source.done and not windows
    first, = source.next_batch()
    first.first_spent_s = 15.
    updated, = source.next_batch()
    assert updated.first_spent_s == 15.
    assert windows[0].native_order == windows[1].native_order
    assert windows[1].positions[0].candidate_ids == ('00-a', '00-b')
    assert not source.next_batch() and not source.next_batch() and source.done


@pytest.mark.parametrize('invalid', ['missing', 'duplicate', 'unknown', 'cancel', 'timeout', 'crash'])
def test_invalid_policy_never_consumes_a_position(invalid):
    from luggage_planning.joint_operation.position_ranking import PositionRankingError

    def fail(window):
        ids = window.native_order
        if invalid == 'cancel':
            state.cancelled = True
        if invalid == 'timeout':
            state.now = window.deadline_s
        if invalid == 'crash':
            raise ConnectionError('offline')
        return {'missing': ids[:-1], 'duplicate': (ids[1], *ids[1:]),
                'unknown': ('other', *ids[1:])}.get(invalid, ids)

    source, state = fixture('canonical', 'priority', 8, position_ranker=fail)
    with pytest.raises(PositionRankingError):
        source.next_batch()
    assert len(source.pending) == 8 and not any(source.schedule.used.values())


def test_layer_reserve_still_limits_custom_order():
    source, _ = fixture('canonical', 'priority', 8, position_ranker=lambda w: w.native_order)
    for _ in range(25):
        assert source.schedule.take('slots', layer='floor')
    assert [p.layer for p in source.next_batch()] == ['upper', 'upper']
    assert len(source.pending) == 6


@pytest.mark.parametrize('mode,policy', CONFIGURATIONS)
def test_prepare_ranker_identity_and_fail_closed(mode, policy):
    def reject(window):
        assert window.request_id and window.observation.geometry_hash
        return ()

    result = prepare(mode, policy, setup=lambda r, i, o: setattr(o, 'position_ranker', reject))
    assert not result['success'] and result['reason'].startswith('POSITION_RANKING_FAILED')
    assert not result['phases'] and not result['certificate_id']
