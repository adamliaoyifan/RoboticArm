from research.packing_newton.sensors.observer.measure import assess, schedule


def test_independent_observation_domain():
    tune, score = set(schedule(True)), set(schedule(False))
    assert len(tune) == 32 and len(score) == 256
    assert not tune & score
    assert all(seed >= 32 for layout, order, seed in tune)
    for layout in ('F0', 'F1', 'F2', 'F3'):
        for order in ('A', 'B'):
            assert {s for f, o, s in score if f == layout and o == order} == set(range(32))


def test_observation_gate():
    assert assess([2]*5, [3]*5)['status'] == 'pass'
    assert assess([2]*5, [2.9]*5)['status'] == 'fail'
    assert assess([2]*5, [3]*4)['status'] == 'not_evaluated'
    assert assess([2]*5, [3]*4+[4])['status'] == 'not_evaluated'
