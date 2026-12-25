from copy import deepcopy
from hashlib import sha256
from itertools import product
import json

import numpy as np
import pytest
from scipy.spatial import ConvexHull

from chain_execution import replay_dynamics
from luggage_newton.mujoco_world import World
from research.newton_scene.pickup_support import platform_stl


@pytest.fixture(scope='module', params=[5, 10])
def recording(request, tmp_path_factory):
    mujoco = pytest.importorskip('mujoco')
    ms = request.param
    path = tmp_path_factory.mktemp('world')
    loaded = {}

    def box(name, center, half, original=None):
        points = np.array(list(product([-1., 1.], repeat=3))) * half + center
        data = platform_stl(points[ConvexHull(points).simplices])
        (path/name).write_bytes(data)
        loaded[str((original or path)/name)] = sha256(data).hexdigest()
        return points

    old = path/'earlier'
    cargo = box('cargo.stl', [0., 0., 0.], [.25, .25, .125])
    floor = box('floor_box.stl', [0., 0., -.125], [1., 1., .125])
    pickup = box('pickup_platform.stl', [-2., 0., -.125], [.5, .5, .125], old)
    info = dict(dt=ms/1000., gravity_m_s2=-9.8, mass_kg=8., mu=.5,
                inertia_kg_m2=[.15, .25, .3], release=[-2., 0., .125, 0., 0., 0., 1.],
                until_saturation=True, cargo=str(path/'cargo.stl'), floor_path=str(old/'pickup_platform.stl'),
                uld=[str(path/'floor_box.stl'), str(old/'pickup_platform.stl')])
    (path/'platform.json').write_text(json.dumps(info))
    physics = World(dict(info, deck_index=0), cargo, [floor, pickup])
    hello = dict(solver='mujoco', version=mujoco.__version__, loaded=loaded,
                 dt_ns=ms*10**6, cargo_substeps=physics.substeps)
    rows = []

    def tick(active, held=None):
        contacts = physics.step(active, held=held)
        bodies = []
        for i in range(active+1):
            pose, twist = held if i == active and held else physics.state(i)
            bodies.append(pose + twist)
        rows.append(dict(seq=len(rows)+1, bodies=bodies, pose=pose, twist=twist, contacts=contacts,
                         phase='HELD' if held else 'RELEASED', floor_contacts=physics.floor_contacts,
                         support_contacts=physics.support_contacts, support_pairs=physics.support_pairs))

    for active in range(2):
        if active:
            physics.spawn()
        tick(active)
        tick(active, ([0., 0., .25*(1+active), 0., 0., 0., 1.], [0.]*6))
        for _ in range(500//ms):
            tick(active)
    physics.close()
    assert rows[-1]['support_pairs']
    return path, hello, rows


def test_relocated_multilayer_run(recording):
    path, hello, rows = recording
    assert not (path/'earlier').exists()
    assert list(replay_dynamics(path, hello, rows)) == rows


@pytest.mark.parametrize('field', ['version', 'solver', 'dt_ns', 'cargo_substeps'])
def test_replay_binds_solver_and_step_period(recording, field):
    path, hello, rows = recording
    with pytest.raises(ValueError, match='MUJOCO_REPLAY_(ENGINE|SUBSTEPS)'):
        list(replay_dynamics(path, {**hello, field: 0}, rows))


@pytest.mark.parametrize('field', ['contacts', 'floor_contacts', 'support_contacts', 'support_pairs'])
def test_consistent_timestamps_cannot_replace_contact_evidence(recording, field):
    path, hello, rows = deepcopy(recording)
    last = rows[-1]
    if field == 'contacts':
        last[field] += 1
    elif field == 'support_pairs':
        last[field][0][2] += 1
    else:
        last[field][0] += 1
    with pytest.raises(ValueError, match=f"MUJOCO_REPLAY_CONTACTS:{last['seq']}"):
        list(replay_dynamics(path, hello, rows))


@pytest.mark.parametrize('sample,axis', [(2, 2), (2, 9), (-1, 0), (-1, 12)])
def test_altered_free_motion_before_settlement_or_during_next_arrival(recording, sample, axis):
    path, hello, rows = deepcopy(recording)
    row = rows[sample]
    row['bodies'][0][axis] += .001
    row['pose'], row['twist'] = row['bodies'][-1][:7], row['bodies'][-1][7:]
    with pytest.raises(ValueError, match=f"MUJOCO_REPLAY_BODY:{row['seq']}:0"):
        list(replay_dynamics(path, hello, rows))
