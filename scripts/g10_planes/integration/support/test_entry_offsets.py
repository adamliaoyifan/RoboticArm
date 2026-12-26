"""Read back the original R1948 directed targets, hypothetical tool shifts and FK."""
from dataclasses import asdict
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from luggage_description.placement_rotation import PlacementRotation
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_planning.joint_operation.atlas_qualification import raw_model_sha256
from luggage_planning.motion.offline_ik import Urdf
from luggage_planning.placement_prior.contracts import Transform

from g10_planes.integration.support import held_scene
from g10_planes.integration.support.entry_offsets import offset_grid, study_pre_pick
from g10_planes.integration.support.workload import sizes


CONFIG = held_scene.DESCRIPTION / 'config/suction_contact_model.yaml'
BOX = sizes()['carryon']


def test_cad_bounds_and_order():
    contact = load_suction_contact_model(CONFIG)
    offsets = offset_grid(BOX, contact)
    assert offsets.shape == (665, 2)
    assert len(set(map(tuple, offsets))) == 665
    np.testing.assert_allclose(np.abs(offsets).max(axis=0), (.17, .09))
    keys = [(round(w*w+d*d, 12), w, d) for w, d in offsets]
    assert keys == sorted(keys)
    with pytest.raises(ValueError, match='NO_CONTACT_FOOTPRINT'):
        offset_grid((.209, .4, .25), contact)
    with pytest.raises(ValueError, match='INVALID_BOX_SIZE'):
        offset_grid((np.nan, .4, .25), contact)


def test_held_request_cannot_be_rebound():
    original = held_scene.HeldCase('carryon', BOX, None, held_scene.WORLD)
    binding = original.tcp_from_box
    initial = asdict(original)
    with pytest.raises(ValueError, match='ATTACHMENT_ALREADY_FIXED'):
        study_pre_pick(None, None, None, BOX, None, None, held_tcp_from_box=binding)
    assert asdict(original) == initial and original.tcp_from_box == binding


def archived_inputs():
    frozen = json.loads((Path(os.environ['probe'])/'run1.json').read_bytes())
    poses = json.loads((Path(os.environ['CE'])/'reach_near.json').read_bytes())
    survey = Path(os.environ['survey'])
    bag = Path(json.loads((survey/'source.json').read_bytes())['path'])
    scene = bag/'scene.yaml'
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(held_scene, 'CONFIG', scene)
        xml, srdf = held_scene.s20_model()
    assert raw_model_sha256(xml, srdf) == frozen['model'] == poses['model_sha256']
    assert sha256(CONFIG.read_bytes()).hexdigest() == frozen['settings_hash']
    frame, = [f for f in yaml.safe_load(scene.read_bytes())['static_transforms']
              if f['child'] == 'container_link' and f['parent'] == 'world']
    world = Transform(frame['translation'], Rotation.from_euler('xyz', frame['rotation_rpy']).as_quat())
    urdf = Urdf(xml)
    rng = np.random.default_rng(1948)
    # The reference draws 256 FK controls before the first random IK seed.
    seed = rng.uniform(*np.asarray(urdf.joint_limits()).T, size=(257, 6))[-1]
    seeds = np.array([held_scene.Q_HOLD, np.zeros(6), seed])
    targets = {}
    for key in frozen['observations']:
        name, yaw = key.split()[0].split('-')
        rotation = PlacementRotation(math.radians(int(yaw)), name in ('WHD', 'HWD'))
        xyz = np.asarray(poses['poses'][key]['center_mm'])/1000
        targets[key] = Transform(xyz, rotation.quaternion())
    return urdf, world, targets, load_suction_contact_model(CONFIG), seeds, poses, frozen


def exercise(inputs, reverse=False):
    urdf, world, targets, contact, seeds, _, _ = inputs
    begin = time.monotonic()
    results = {key: study_pre_pick(urdf, world, targets[key], BOX, contact, seeds)
               for key in (reversed(targets) if reverse else targets)}
    return results, time.monotonic()-begin


def check_sample(inputs, key, sample):
    urdf, world, targets, _, _, poses, frozen = inputs
    anchor = np.asarray(poses['poses'][key]['tool'])
    assert sample.target == targets[key]
    axes = Rotation.from_quat(world.compose(sample.target).quaternion_xyzw).as_matrix()
    expected = anchor[:3, 3] + sample.offsets_wd_m @ axes[:, :2].T
    np.testing.assert_allclose(sample.reach.tool_xyz_m, expected, atol=1e-10, rtol=0)
    assert np.linalg.norm(sample.offsets_wd_m[0]) == 0
    rotation = Rotation.from_quat(sample.reach.tool_quaternion_xyzw)
    np.testing.assert_allclose(rotation.as_matrix(), anchor[:3, :3], atol=1e-10)
    summary = sample.summary()
    reference = frozen['observations'][key]
    assert summary['scope'] == 'pre_pick_hypothesis' and not summary['execution_permit']
    assert summary['sampled'] == 665 and summary['ik_trials'] <= 30
    for name in ('not_excluded','nearest_grid_not_excluded_mm','sampled_ik','ik_trials','witness_mm'):
        assert summary[name] == reference.get(name), (key, name)
    if sample.witness:
        i = sample.witness.index
        fk = urdf.tcp(sample.witness.joints, urdf.path_to('suction_contact_frame'))
        assert np.linalg.norm(fk[:3, 3] - expected[i]) <= 1e-5
        assert (Rotation.from_matrix(fk[:3, :3]).inv() * rotation).magnitude() <= 1e-5
    return dict(summary, target=asdict(sample.target), yaw_deg=int(key.split()[0].split('-')[1]),
                witness=asdict(sample.witness) if sample.witness else None)


@pytest.mark.skipif(not os.getenv('ENTRY_OUT'), reason='requires the archived endpoint campaign')
def test_offset_campaign():
    folder = Path(os.environ['ENTRY_OUT'])/'offsets'
    folder.mkdir()
    inputs = archived_inputs()
    times = []
    for run in range(6):
        results, elapsed = exercise(inputs, reverse=bool(run % 2))
        summaries = {}
        for key, item in results.items():
            if run == 0:
                np.savez_compressed(folder/(key+'.npz'), offsets_wd_m=item.offsets_wd_m,
                    tool_xyz_m=item.reach.tool_xyz_m, quaternion=item.reach.tool_quaternion_xyzw,
                    gap_m=item.reach.gap_m, excluded=item.reach.excluded)
            summaries[key] = check_sample(inputs, key, item)
        assert len(summaries) == 10
        if run == 0:
            (folder/'summary.json').write_text(json.dumps(dict(
                model=inputs[6]['model'], contact=inputs[3].identity_hash, wdh=BOX,
                observations=summaries), indent=2, allow_nan=False)+'\n')
        else:
            times.append(elapsed)
    assert summaries['WDH-0 entry']['witness_mm'] == [-20, 0]
    assert summaries['WDH-180 entry']['witness_mm'] == [20, 0]
    assert summaries['HWD-270 all']['nearest_grid_not_excluded_mm'] == [-110, 50]
    assert summaries['HWD-270 all']['sampled_ik'] == 'unresolved'
    (folder/'timings.json').write_text(json.dumps(times)+'\n')
    assert len(times) == 5 and max(times) <= 10
