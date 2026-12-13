import pytest
from luggage_planning.joint_operation.demand_groups import DemandGroups


def test_equivalent_consumers_share_cursor_and_keep_remaining_coverage():
    pool = DemandGroups(); calls = []
    def produce(stop):
        calls.append(1)
        yield from range(6)
    a = pool.rows(('same',), produce, lambda:False)
    assert next(a) == 0
    a.close()
    b = pool.rows(('same',), produce, lambda:False)
    c = pool.rows(('same',), produce, lambda:False)
    assert next(b) == 1 and next(c) == 2
    assert list(b) == [3,4,5] and list(c) == []
    assert len(calls) == 1
    assert list(pool.rows(('same',), produce, lambda:False)) == []
    assert list(pool.rows(('other-grasp',), produce, lambda:False)) == list(range(6))


def test_capacity_preserves_unseen_family_and_pause_keeps_cursor():
    pool = DemandGroups(1); paused = [False]
    a = pool.rows('first', lambda stop:iter(range(3)), lambda:paused[0])
    assert next(a) == 0
    paused[0] = True
    assert next(a) is None
    paused[0] = False
    assert list(a) == [1,2]
    assert list(pool.rows('second', lambda stop:iter(range(3)), lambda:False)) == [0,1,2]
    assert pool.stats()['fallback'] == 1


def test_interrupted_producer_is_not_a_completed_family():
    pool = DemandGroups(); checks = iter([False, True])
    def interrupted(stop):
        if stop(): return
        yield 1
    assert list(pool.rows('k', interrupted, lambda:next(checks))) == []
    assert list(pool.rows('k', lambda stop:iter([1,2]), lambda:False)) == [1,2]


def test_error_does_not_poison_family_and_close_releases_generators():
    pool = DemandGroups(); closed = []
    def bad(stop):
        yield 1
        raise ValueError('broken')
    stream = pool.rows('bad', bad, lambda:False)
    assert next(stream) == 1
    with pytest.raises(ValueError): next(stream)
    assert 'bad' not in pool.entries
    def good(stop):
        try: yield from range(10)
        finally: closed.append(True)
    stream = pool.rows('good', good, lambda:False)
    assert next(stream) == 0
    pool.close()
    assert closed == [True]
