import json
import pytest

from packing_newton.episodes.environment import Task, perturb, digest


def test_disturbance_is_independent_of_calls():
    prior = perturb('F1', 'A', 1, 2)
    for i in range(1, 4):
        assert all(abs(x) <= .005 for x in perturb('F3', 'B', 33, i))
    assert prior == perturb('F1', 'A', 1, 2)


@pytest.mark.parametrize('corruption', ['holding', 'velocity', 'map', 'terminal'])
def test_incomplete_restore_evicts_only_requested_world(tmp_path, corruption):
    task = Task.__new__(Task)
    task.worlds = {1: 'a', 2: 'b'}
    path = tmp_path/'frozen.json'
    data = dict(holding=False, velocities=[[0.]*6], poses=[[0.]*7], view={'map':'fresh'})
    original = digest(data)
    if corruption == 'holding':
        data['holding'] = True
    if corruption == 'velocity':
        data['velocities'] = []
    if corruption == 'map':
        data['view']['map'] = 'other'
    if corruption == 'terminal':
        data['terminal'] = 'NO_POSITION'
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='INVALID_STABLE_SNAPSHOT'):
        task.restore(1, dict(path=str(path), sha256=original if corruption == 'map' else digest(data)))
    assert task.worlds == {2:'b'}


def test_no_dispatch_after_interruption_or_stale_id():
    task = Task.__new__(Task)
    task.worlds = {0:dict(observation={'order':['authorized']}, actions=[])}
    with pytest.raises(ValueError, match='INVALID_OR_REPEATED_ACTION'):
        task.step(0, 'unseen')
    task.worlds[0]['terminal'] = 'INTERRUPTED'
    with pytest.raises(ValueError, match='INVALID_OR_REPEATED_ACTION'):
        task.step(0, 'authorized')
