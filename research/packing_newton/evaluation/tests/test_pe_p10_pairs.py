from copy import deepcopy
import pytest
from packing_newton.evaluation.pairs import workload, index, compare


def dataset():
    jobs = workload([0])
    rows = [dict(**job, actions=[dict(id='one', displacement=[0., 0.])],
                 terminal='NO_POSITION', stable=1, volume_m3=.1, snapshot={'sha256':'a'},
                 observations=[dict(generation=i, stamp_ns=i+1, map_sha256='v') for i in range(2)])
            for job in jobs]
    return jobs, rows


def test_workload():
    assert len(workload(range(32))) == 256
    jobs, rows = dataset()
    result = compare(index(rows, jobs), index(rows[::-1], jobs), jobs)
    assert result['counts'] == {'tie':8} and not result['complete']['variant']
    with pytest.raises(ValueError):
        workload([0,0])


@pytest.mark.parametrize('fault', ['missing', 'duplicate', 'observation', 'short', 'disturbance', 'leak'])
def test_incomplete_or_crossed_case(fault):
    jobs, rows = dataset()
    variants = deepcopy(rows)
    row = variants[0]
    if fault == 'missing':
        variants.pop()
    elif fault == 'duplicate':
        variants.append(row)
    elif fault == 'observation':
        row['observations'].pop()
    elif fault == 'short':
        row['terminal'] = 'COMPLETE'
    elif fault == 'disturbance':
        row['actions'][0]['displacement'][0] += .02
    elif fault == 'leak':
        row['observations'][0]['map_sha256'] = 'other'
    with pytest.raises(ValueError):
        compare(index(rows, jobs), index(variants, jobs), jobs)


def test_action_changes_before_later_map():
    jobs, rows = dataset()
    variants = deepcopy(rows)
    variants[0]['actions'][0]['id'] = 'two'
    variants[0]['observations'][1]['map_sha256'] = 'new'
    result = compare(index(rows, jobs), index(variants, jobs), jobs)
    assert result['pairs'][0]['first_different_action'] == 0
