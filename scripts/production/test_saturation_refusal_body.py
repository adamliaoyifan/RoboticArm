from copy import deepcopy
import json
import math

import numpy as np
import pytest

from chain_execution import RefusedBody, audit_states, execution, pickup_pose_matches
from luggage_newton.truth_pickup import settled_pickup_step
from test_simulation_saturation import GEOMETRY, dynamic_steps


DT = 10_000_000


def terminal_steps():
    rows, events = dynamic_steps()
    for _ in range(110):
        row = deepcopy(rows[-1])
        row.update(seq=row['seq']+1, sim_ns=row['sim_ns']+DT)
        row['clearance'].update(seq=row['seq'], sim_ns=row['sim_ns'])
        rows.append(row)
    pickup = settled_pickup_step(rows, rows[-101]['seq'])
    return rows, events, {k: deepcopy(pickup[k]) for k in ('seq', 'sim_ns', 'epoch', 'arrival', 'pose')}


def audit(rows, events, **kwargs):
    return audit_states(iter(rows), events, GEOMETRY, 1, DT, 2, len(rows), np.eye(4), dynamic=True, **kwargs)


def test_free_fall_after_settled_pickup():
    rows, events, pickup = terminal_steps()
    assert len(audit(rows, events)) == 2
    z = pickup['pose'][2]
    for i, row in enumerate(rows[-100:], 1):
        row['contacts'] = 0
        row['twist'][2] = -9.81 * i / 100
        z += row['twist'][2] / 100
        row['pose'][2] = z
        row['bodies'][-1] = row['pose'] + row['twist']
    with pytest.raises(ValueError, match='REFUSAL'):
        audit(rows, events)


@pytest.mark.parametrize('dt', [5_000_000, 10_000_000])
def test_normal_settling_before_truth_then_continuous_support(dt):
    rows, _, _ = terminal_steps()
    samples = rows[-111:]
    for row in samples:
        row['sim_ns'] = row['seq'] * dt
    for row in samples[:2]:
        row.update(contacts=2, twist=[0., 0., -.105, 0., .455, 0.])
        row['pose'][2] += .001
        row['bodies'][-1] = row['pose'] + row['twist']
    pickup = samples[2 + 100_000_000 // dt]
    samples[-1]['pose'][-1] = -1.
    samples[-1]['twist'] = [.02, 0., 0., 0., 0., .05]
    samples[-1]['bodies'][-1] = samples[-1]['pose'] + samples[-1]['twist']

    def replay():
        body = RefusedBody(pickup)
        for row in samples:
            body.step(row, rows[-112]['q'])
        body.finish()

    replay()
    samples[2]['contacts'] = 0
    with pytest.raises(ValueError, match='REFUSAL_PICKUP'):
        replay()


@pytest.mark.parametrize('damage', [
    dict(seq=408), dict(seq=520), dict(seq=None), dict(seq=419.), dict(seq=418, sim_ns=418*DT),
    dict(epoch=True), dict(epoch=2), dict(sim_ns=419.*DT), dict(sim_ns=420*DT),
    dict(arrival=dict(model_name='carryon_1_3', generation=3)),
    dict(arrival=dict(model_name='carryon_1_5', generation=5.)),
    dict(pose=None), dict(pose=[0., 0., .101, 0., 0., 0., 1.]),
])
def test_must_observe_exact_settled_pickup(damage):
    rows, events, pickup = terminal_steps()
    with pytest.raises(ValueError, match='REFUSAL'):
        audit(rows, events, pickup=dict(pickup, **damage))


def test_recording_requires_terminal_truth(tmp_path, monkeypatch):
    from luggage_newton import assets
    from research.newton_scene import motion_replay

    rows, events, pickup = terminal_steps()
    hello = dict(epoch=1, dt_ns=DT, loaded=['/assets/'+assets.CARGO_MESH])
    manifest = dict(until_saturation=True, loaded_boxes=2, steps=len(rows), newton_assets_sha256='fixture')
    frames = dict(container_link=np.eye(4), elfin_base_link=np.eye(4))
    monkeypatch.setattr(assets, 'require_release', lambda *args: None)
    monkeypatch.setattr(motion_replay, 'model_inputs', lambda path: (None, dict(frames=frames)))
    monkeypatch.setattr('chain_execution.floor_geometry', lambda hello: GEOMETRY)
    monkeypatch.setattr('chain_execution.replay_dynamics', lambda world, hello, rows: rows)
    (tmp_path/'hello.json').write_text(json.dumps(hello))
    for name, data in [('steps', rows), ('vacuum', events)]:
        (tmp_path/f'{name}.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in data))

    def replay(*terminal):
        truth = [rows[0], rows[204], *terminal]
        (tmp_path/'truth_pickup.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in truth))
        return execution(tmp_path, manifest)

    assert len(replay(pickup)) == 2
    for missing in ([], [None], [pickup, pickup], [dict(pickup, seq=520)]):
        with pytest.raises(ValueError, match='REFUSAL_PICKUP'):
            replay(*missing)


@pytest.mark.parametrize('field', ['seq', 'epoch', 'sim_ns'])
def test_physical_pickup_requires_integer_identity(field):
    rows, events, pickup = terminal_steps()
    row = rows[pickup['seq']-1]
    row[field] = float(row[field])
    with pytest.raises(ValueError):
        audit(rows, events, pickup=pickup)


@pytest.mark.parametrize('damage', [
    dict(contacts=0), dict(contacts=-1), dict(contacts=None), dict(contacts=1.), dict(contacts=True),
    dict(twist=[.016, .015, 0., 0., 0., 0.]), dict(twist=[0., 0., 0., .04, 0., .04]),
    dict(twist=[0.]*5), dict(twist=[False]*6), dict(twist=[None]*6), dict(twist=[math.nan]*6),
    dict(dq=[False]*6), dict(dq=[None]*6),
    dict(pose=[0., 0., .08, 0., 0., 0., 1.]), dict(pose=[.02, 0., .1, 0., 0., 0., 1.]),
    dict(pose=[0., 0., .1, 0., 0., 1., 0.]), dict(pose=[0., 0., math.inf, 0., 0., 0., 1.]),
    dict(floor_contacts=[1, 1, 1], support_contacts=[1, 1, 1]),
    dict(support_contacts=[1, 1, 1], support_pairs=[[0, 2, 1]]),
    dict(support_pairs=[[2, 0, 1]]),
])
def test_one_bad_sample_cannot_be_hidden_by_recovery(damage):
    rows, events, pickup = terminal_steps()
    row = rows[-50]
    row.update(damage)
    row['bodies'][-1] = row['pose'] + row['twist']
    with pytest.raises(ValueError, match='REFUSAL'):
        audit(rows, events, pickup=pickup)


def test_forged_contacts_and_zero_twist_cannot_hide_slow_drift_through_last_sample():
    rows, events, pickup = terminal_steps()
    for i, row in enumerate(rows[-100:], 1):
        row['pose'][0] = i * .0001
        row['bodies'][-1] = row['pose'] + row['twist']
    assert len(audit(rows, events, pickup=pickup)) == 2
    rows[-1]['pose'][0] = rows[-1]['bodies'][-1][0] = math.nextafter(.01, math.inf)
    with pytest.raises(ValueError, match='REFUSAL_DRIFT'):
        audit(rows, events, pickup=pickup)


def test_platform_pose_is_sign_invariant_with_inclusive_one_cm_limit():
    pose = [0., 0., .1, 0., 0., .6, .8]
    opposite = [.01, 0., .1, 0., 0., -.6, -.8]
    assert pickup_pose_matches(opposite, pose)
    opposite[0] = math.nextafter(.01, math.inf)
    assert not pickup_pose_matches(opposite, pose)


@pytest.mark.parametrize('bad', [
    None, 'invalid', [0.]*6, [0.]*8, [0.]*7, [0.]*6+[True], [0.]*6+[None],
    [math.nan]+[0.]*5+[1.], [0.]*6+[math.inf], [0.]*6+[1.001],
    [0.]*5+[math.sin(.011), math.cos(.011)],
])
def test_invalid_or_rotated_pickup_pose(bad):
    pose = [0.]*6 + [1.]
    assert not pickup_pose_matches(bad, pose)
    assert not pickup_pose_matches(pose, bad)
