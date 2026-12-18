import numpy as np
import pytest

from check_drop import settlement


def test_floor_witness_and_tail_are_required():
    geometry = np.array([[0., 0., -.1]]), np.array([[-1., -1., 0.], [1., 1., 0.]])
    rows = [[0., 0., .1, 0., 0., 0., 1., *([0.] * 6)] for _ in range(4)]
    contacts = [0, 1, 1, 1]
    assert settlement(rows, contacts, geometry, 3)['minimum_gap_m'] == 0
    with pytest.raises(ValueError, match='NO_FLOOR_SUPPORT'):
        settlement(rows, [0, 1, 0, 1], geometry, 3)
    for i, column, value, error in [(0, 2, .098, 'PENETRATION'), (1, 7, .1, 'NOT_SETTLED'),
                                    (2, 12, .1, 'NOT_SETTLED'), (2, 0, 2., 'OUTSIDE')]:
        bad = [r[:] for r in rows]
        bad[i][column] = value
        with pytest.raises(ValueError, match=error):
            settlement(bad, contacts, geometry, 3)
