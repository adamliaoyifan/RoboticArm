import json

import pytest

from research.newton_scene.control_audit import RELEASE, audit


@pytest.fixture
def recorded(tmp_path):
    folder = tmp_path / 'arm10'
    folder.mkdir()

    def save(path, record):
        (folder/path).write_text(json.dumps(record))

    save('../manifest.json', dict(commit='revision'))
    save('graph.json', dict(clocks=1, controllers={
        'joint_state_broadcaster': 'active', 'elfin_arm_controller': 'active'}))
    save('manifest.json', dict(dt_ms=10, teardown_exit_code=0, residuals_after=[], dirty=[],
         domain=88, engine='newton', stage='08b', pid=42, release=RELEASE, revision='revision',
         outcome='ARM_SESSION_COMPLETE', steps=120))
    save('hello.json', dict(release=RELEASE, solver='SolverKamino', bridge=42, epoch=21))
    samples, events, rows = [], [], []
    for i in range(1,121):
        q = [.2 if i == 3 else 0.] * 6
        dq = [.2 if i == 10 else 0.] * 6
        samples.append(dict(q=q, dq=dq, t=i*10000000))
        if i in (3,6,10):
            events.append(dict(actual=samples[-1], status=5 if i==10 else 4,
                               target=[0. if i==6 else .2]*6, code=0, duplicate_cancel_code=3))
        r = dict(q=q, dq=dq, seq=i, sim_ns=i*10000000, epoch=21)
        if i > 1:
            r['target'] = q
        rows.append(json.dumps(r))
    (folder/'steps.jsonl').write_text('\n'.join(rows))
    save('fjt.json', dict(events=events, samples=samples))
    return folder


def score(path):
    limits = [dict(max_velocity=1.57, max_acceleration=3.14)]*6
    return audit(path, limits, [[0.]*6,[.2]*6])


def test_successful_action_can_still_exceed_acceleration(recorded):
    assert not score(recorded)['within_limits']


@pytest.mark.parametrize('fault', ['feedback', 'missing', 'cancel', 'route'])
def test_reject_unobserved_motion(recorded, fault):
    path = recorded/'fjt.json'
    data = json.loads(path.read_bytes())
    if fault == 'feedback':
        data['samples'][1]['q'][0] = .1
    elif fault == 'missing':
        data['samples'].pop(1)
    elif fault == 'cancel':
        data['events'][-1]['status'] = 4
    else:
        data['events'][0]['target'] = [0.]*6
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        score(recorded)
