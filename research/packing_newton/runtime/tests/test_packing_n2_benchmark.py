import numpy as np
import pytest

from packing_newton.benchmark import GPU_BATCHES, _check, _expand_tuning, fastest, intervals, verdict


def test_tail_and_ties():
    assert intervals(5, 2) == [(0, 2), (2, 4), (4, 5)]
    assert fastest({32: [3, 3, 5], 8: [3, 3, 3], 4: [1, 2, 10]}) == 8


def test_slow_or_noisy_is_not_a_pass():
    assert verdict([], [])['status'] == 'not_evaluated'
    assert verdict([2] * 5, [3] * 5)['status'] == 'pass'
    assert verdict([2] * 5, [2.99] * 5)['status'] == 'fail'
    assert verdict([2] * 5, [3] * 4 + [4])['status'] == 'not_evaluated'


def test_tuning_preserves_rows_and_exercises_each_width():
    rows = np.arange(40)
    expanded = _expand_tuning(rows)
    np.testing.assert_array_equal(expanded.reshape(32, 40), np.tile(rows, (32, 1)))
    for width in GPU_BATCHES:
        batches = intervals(len(expanded), width)
        assert max(b-a for a, b in batches) == width
        assert sum(b-a for a, b in batches) == 1280
    with pytest.raises(ValueError, match='TUNING_GROUPS'):
        _expand_tuning(expanded)


def test_reject_divergence_before_measuring(tmp_path):
    expected = np.array([[0, 1]], dtype=np.int32)
    with pytest.raises(ValueError, match='DECISION_MISMATCH'):
        _check(expected[:, ::-1], expected, tmp_path)
    with np.load(tmp_path / 'divergence.npz', allow_pickle=False) as saved:
        np.testing.assert_array_equal(saved['expected'], expected)
        np.testing.assert_array_equal(saved['actual'], expected[:, ::-1])
