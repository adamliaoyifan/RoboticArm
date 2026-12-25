from copy import copy, deepcopy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from chain_records import iter_rows, transition_steps
from chain_vacuum import _HeldPhysics, check_vacuum, read
from luggage_newton.assets import CARGO_MESH
from luggage_newton.pickup_departure import PickupDeparture
from luggage_newton.rigid import RigidHold
from luggage_newton.vacuum import FRAME, tool
from luggage_planning.motion.offline_ik import JOINTS


WORLD = (Path(__file__).resolve().parents[2]/'docs/status/evidence/sim-mainline'
         /'closure_w2_10r.20261224_5feb1513/R01/world')


@pytest.fixture
def physics():
    arm = SimpleNamespace(joints={name: dict(child=name, axis=[0., 0., 1.]) for name in JOINTS})
    cargo = np.array([[0., 0., 0.], [1., 0., 1.], [0., 1., 1.]])
    floor = np.array([[-2., -2., 0.], [2., -2., 0.], [0., 2., 0.]])
    geometry = dict(carryon=cargo, uld=floor, pedestal=floor + [10., 0., 0.])
    guard = PickupDeparture(np.vstack((cargo, [0., 0., 1.])), floor)
    return _HeldPhysics(arm, np.eye(4), geometry.items(), guard)


@pytest.mark.parametrize('ms', [5, 10])
def test_rotating_joint_contributes_linear_and_angular_velocity(physics, ms):
    frames = {name: np.eye(4).tolist() for name in [*JOINTS, FRAME]}
    frames[FRAME][0][3] = .25
    row = dict(seq=1, dt_ns=ms*1_000_000, base_fk=frames, dq=[2.] + [0.]*5,
               tcp_velocity=[0., .5, 0., 0., 0., 2.])
    physics.check_velocity(row)
    for index in (1, 5):
        bad = row['tcp_velocity'].copy()
        bad[index] = 0.
        with pytest.raises(ValueError, match='TCP_VELOCITY'):
            physics.check_velocity(dict(row, tcp_velocity=bad))


def test_identical_pose_still_requires_the_same_clearance(physics):
    hit = dict(pair=['carryon', 'uld'], gap_m=1., points=[[0., 0., 1.], [0., 0., 0.]])
    row = dict(seq=1, arrival=dict(generation=1), bodies=[], pose=[0., 0., 1., 0., 0., 0., 1.],
               payload_clearance=hit)
    physics.check_clearance(row)
    hit['gap_m'] = .5
    with pytest.raises(ValueError, match='PAYLOAD_CLEARANCE'):
        physics.check_clearance(dict(row, seq=2))


@pytest.fixture(scope='module')
def recorded():
    if not WORLD.is_dir() or not all(Path(name).is_file() for name in read(WORLD/'hello.json')['loaded']
                                     if name.endswith('/' + CARGO_MESH)):
        pytest.skip('R01 diagnostics or pinned assets not installed')
    truth = list(iter_rows(WORLD/'truth_pickup.jsonl'))
    checker = check_vacuum(WORLD, [p['arrival'] for p in truth], truth, 0)
    events = list(iter_rows(WORLD/'vacuum.jsonl'))
    targets = [e['seq'] for e in events[:6]] + [7745, 10693, 15096, 28019, 31984, 43577, 45800]
    rows = {r['seq']: r for r in transition_steps(WORLD, [dict(seq=i) for i in sorted(targets)])}
    return checker, rows


def replay(recorded, change=None, seq=None):
    checker, rows = recorded
    held = copy(checker)
    for key, row in rows.items():
        if key == seq:
            row = deepcopy(row)
            change(row)
            row['bodies'][row['arrival']['generation']//2] = row['pose'] + row['twist']
        held.step(row)


def test_held_motion_matches_recorded_static_and_placed_meshes(recorded):
    replay(recorded)


@pytest.mark.parametrize('fault', ['lower', 'rotate', 'linear', 'angular'])
def test_regenerated_rigid_sample_cannot_hide_an_impossible_tcp(recorded, fault):
    checker, rows = recorded

    def tcp(row):
        return tool(checker.container_base, row['base_fk'][FRAME], row['tcp_velocity'])

    attach = rows[6260]
    hold = RigidHold(tcp(attach), attach['pose'])

    def change(row):
        frame = row['base_fk'][FRAME]
        if fault == 'lower':
            frame[2][3] -= .115
        elif fault == 'rotate':
            for axis in frame[:3]:
                axis[0], axis[1] = -axis[0], -axis[1]
        else:
            row['tcp_velocity'][0 if fault == 'linear' else 4] += .1
        row['pose'], row['twist'] = hold.sample(tcp(row))

    with pytest.raises(ValueError, match='CLEARANCE' if fault in ('lower', 'rotate') else 'TCP_VELOCITY'):
        replay(recorded, change, 15096 if fault == 'lower' else 10693)


@pytest.mark.parametrize('seq', [6260, 6261, 10693, 15126])
def test_measured_joint_velocity_includes_switch_samples(recorded, seq):
    def change(row):
        row['dq'][2] += .1

    with pytest.raises(ValueError, match='TCP'):
        replay(recorded, change, seq)


@pytest.mark.parametrize('field', ['payload_clearance', 'placed_clearance'])
@pytest.mark.parametrize('fault', ['higher', 'lower', 'points', 'pair'])
def test_positive_clearance_requires_the_recorded_mesh_witness(recorded, field, fault):
    def change(row):
        record = row[field]
        if fault == 'points':
            record['points'][0][1] += .05
        elif fault == 'pair':
            record['pair'].reverse()
        else:
            record['gap_m'] *= 2 if fault == 'higher' else .5

    with pytest.raises(ValueError, match='CLEARANCE'):
        replay(recorded, change, 31984)


def test_another_placed_mesh_can_become_the_nearest_contact(recorded):
    def change(row):
        other = 1 - row['placed_clearance']['body']
        row['bodies'][other][:7] = row['pose']
        row['bodies'][other][0] += .01

    with pytest.raises(ValueError, match='CLEARANCE'):
        replay(recorded, change, 45800)


@pytest.mark.parametrize('body', [1, False])
def test_placed_witness_must_identify_the_correct_body(recorded, body):
    def change(row):
        row['placed_clearance']['body'] = body

    with pytest.raises(ValueError, match='PLACED_CLEARANCE'):
        replay(recorded, change, 31984)
