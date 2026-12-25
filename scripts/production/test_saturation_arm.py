import json

import numpy as np
import pytest

from chain_arm import ArmReplay
from luggage_newton import control
from luggage_planning.motion.offline_ik import JOINTS
from research.newton_scene import motion_clearance, motion_replay


@pytest.fixture
def model(tmp_path, monkeypatch):
    names = ['elfin_base_link', *[f'elfin_link{i}' for i in range(1, 7)], 'suction_contact_frame']
    links = ''.join(f'<link name="{name}"/>' for name in names)
    joints = ''.join(
        f'<joint name="{joint}" type="revolute"><parent link="{names[i]}"/>'
        f'<child link="{names[i+1]}"/><axis xyz="0 0 1"/>'
        '<limit lower="-2" upper="2" velocity="1.57"/></joint>'
        for i, joint in enumerate(JOINTS))
    xml = (f'<robot name="arm">{links}{joints}<joint name="tcp" type="fixed">'
           '<parent link="elfin_link6"/><child link="suction_contact_frame"/>'
           '<origin xyz="0.1 0 0"/></joint></robot>')
    report = dict(frames={name: np.eye(4).tolist() for name in ('elfin_base_link', 'container_link')},
                  validation=dict(poses=dict(pickup_observe_sim=dict(values=[0.]*6))),
                  views=dict(pickup_observe_sim=dict(world_from_link=dict.fromkeys(names))))
    (tmp_path/'fk').mkdir()
    (tmp_path/'fk/scene.urdf').write_text(xml)
    (tmp_path/'fk/report.json').write_text(json.dumps(report))
    face = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]])
    geometry = dict(elfin_link2=face, carryon=face, pedestal=face + [0., 0., -2.])
    pairs = [('elfin_link2', 'pedestal'), ('elfin_link2', 'carryon')]
    monkeypatch.setattr(motion_replay, 'model_inputs', lambda root: (root, report))
    monkeypatch.setattr(motion_clearance, 'movement_scene',
                        lambda *args: motion_clearance.MeshDistances(geometry, pairs))
    monkeypatch.setattr(control, 'accelerations', lambda root: [3.14]*6)
    return tmp_path, names


def sample(model, seq=1, dt=10_000_000):
    frames = {name: np.eye(4).tolist() for name in model[1]}
    frames['suction_contact_frame'][0][3] = .1
    pose = [0., 0., 1., 0., 0., 0., 1.]
    return dict(seq=seq, sim_ns=seq*dt, q=[0.]*6, dq=[0.]*6, base_fk=frames,
                pose=pose, arrival=dict(generation=1), bodies=[pose+[0.]*6],
                clearance=dict(seq=seq, sim_ns=seq*dt, gap_m=1., pair=['elfin_link2', 'carryon'],
                               points=[[0., 0., 0.], [0., 0., 1.]]))


@pytest.mark.parametrize('dt', [5_000_000, 10_000_000])
def test_servo_updates_every_ten_ms_at_both_step_periods(model, dt):
    replay = ArmReplay(model[0], dt)
    for seq in range(1, 8):
        row = sample(model, seq, dt)
        if seq > 1 and (seq-1)*dt % 10_000_000 == 0:
            row['target'] = [0.]*6
        replay.step(row)


@pytest.mark.parametrize('link', ['elfin_base_link', 'elfin_link2', 'elfin_link6', 'suction_contact_frame'])
@pytest.mark.parametrize('fault', ['translation', 'rotation', 'homogeneous', 'missing'])
def test_every_link_matches_measured_joints(model, link, fault):
    replay = ArmReplay(model[0], 10_000_000)
    row = sample(model)
    frame = row['base_fk'][link]
    if fault == 'translation':
        frame[2][3] -= .115
    elif fault == 'rotation':
        frame[0][0] = frame[1][1] = -1.
    elif fault == 'homogeneous':
        frame[3][2] = .1
    else:
        del row['base_fk'][link]
    with pytest.raises(ValueError, match='FK|ARM_TRANSFORM'):
        replay.step(row)


@pytest.mark.parametrize('field', ['q', 'dq', 'target'])
def test_command_does_not_match_feedback(model, field):
    replay = ArmReplay(model[0], 10_000_000)
    replay.step(sample(model))
    row = dict(sample(model, seq=2), target=[0.]*6)
    row[field][2] = .1
    with pytest.raises(ValueError, match='ARM_FEEDBACK'):
        replay.step(row)


@pytest.mark.parametrize('field', ['gap_m', 'pair', 'points', 'seq', 'sim_ns'])
def test_positive_gap_requires_same_mesh_witness(model, field):
    replay = ArmReplay(model[0], 10_000_000)
    row = sample(model)
    row['clearance'][field] = dict(gap_m=.9, pair=['elfin_link2', 'pedestal'],
                                   points=[[0., 0., 0.], [1., 0., 0.]], seq=2, sim_ns=1)[field]
    with pytest.raises(ValueError, match='ARM_CLEARANCE'):
        replay.step(row)


@pytest.mark.parametrize('gap', [0., .5])
def test_prior_cargo_can_invalidate_arm_clearance_at_rest(model, gap):
    replay = ArmReplay(model[0], 10_000_000)
    row = sample(model)
    row['arrival']['generation'] = 3
    row['bodies'].insert(0, [0., 0., gap, 0., 0., 0., 1.] + [0.]*6)
    with pytest.raises(ValueError, match='ARM_CLEARANCE'):
        replay.step(row)
