"""Registered staged capacity: pins reproduce from Newton 1.6.1, and the
4-6 body raw physics recorded by the stack studies re-derives from disk."""
import json
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest

from research.newton_scene import drop, entry_backend as eb
from research.newton_scene.candidate_inputs import KERNELS, ROLE_KERNELS, registered_kernels
from research.newton_scene.body_balance import balance, intervals
from research.newton_scene.shape_roles import ordered_contacts

# Layer counts 4-6 of the alternating stack studies (dynamic cargo first,
# floor last). Identical kernel.sha256 in both evidence trees, all step/gap
# variants.
STAGED = ((4, '4-0'), (5, '5-0'), (6, '6-0'))
EVIDENCE = Path(os.environ.get(
    'NEWTON_STACK_EVIDENCE',
    '/home/adamliao/work/elfin_humble_ws/docs/status/evidence/newton-migration/19-architecture'))
TREES = ('stack-margin-01/alt50', 'p01-production/physics/alt30',
         'p01-production/physics/alt30fast')


def read(path):
    return json.loads(Path(path).read_bytes())


@pytest.mark.parametrize('bodies,key', STAGED)
def test_stage_reproduces_registered_kernel_pin(tmp_path, bodies, key):
    if not drop.PYTHON.exists():
        pytest.skip('Newton environment unavailable')
    probe = (
        "import hashlib, sys\n"
        "from pathlib import Path\n"
        "sys.path.insert(0, sys.argv[1])\n"
        "from research.newton_scene import entry_backend as eb\n"
        "bodies = int(sys.argv[3])\n"
        "target = eb.stage(Path(sys.argv[2]), bodies, common_anchors=True,\n"
        "                  cargo_shapes=list(range(bodies)))\n"
        "print(hashlib.sha256(target.read_bytes()).hexdigest())\n")
    out = subprocess.check_output(
        [str(drop.PYTHON), '-I', '-c', probe, str(Path(eb.__file__).parents[2]),
         str(tmp_path), str(bodies)], text=True)
    assert out.strip() == ROLE_KERNELS[key]


def test_stage_rejects_beyond_registered_capacity(tmp_path):
    with pytest.raises(ValueError):
        eb.stage(tmp_path, 7, cargo_shapes=list(range(7)), common_anchors=True)


def test_stage_rejects_unbound_three_bodies(tmp_path):
    with pytest.raises(ValueError):
        eb.stage(tmp_path, 3)


@pytest.mark.parametrize('tree', TREES)
@pytest.mark.parametrize('bodies,key', STAGED)
def test_on_disk_physics_matches_registered_pins(tree, bodies, key):
    folder = EVIDENCE/tree/str(bodies)
    if not (folder/'steps.bin').exists():
        pytest.skip(f'stack evidence unavailable: {folder}')
    manifest = read(folder/'manifest.json')
    runtime = read(folder/'runtime.json')
    assert manifest['cargo_shapes'] == list(range(bodies))
    assert manifest['common_anchors'] and not manifest['static_first']
    assert registered_kernels(manifest) == runtime['kernels']
    assert runtime['kernels']['kernel'] == ROLE_KERNELS[key]
    assert runtime['kernels']['integrator'] == KERNELS['integrator']
    assert runtime['kernels']['contacts_patch'] == ROLE_KERNELS['contacts_patch']
    for name, digest in runtime['kernels'].items():
        assert (folder/f'{name}.sha256').read_text().strip() == digest

    states = np.fromfile(folder/'steps.bin', '<f4').reshape(-1, 13*bodies + 1).astype(float)
    raw = np.fromfile(folder/'contacts.bin', '<f4').reshape(-1, 19).astype(float)
    manifest['shape_receipt'] = runtime['shape_receipt']
    result = read(folder/'result.json')
    assert result['balance'] == balance(manifest, states, raw)
    q = states[:, :-1].reshape(-1, bodies, 13)
    assert np.allclose(q[0, :, :7], manifest['poses']) and not q[0, :, 7:].any()

    # The settled floor carries every stacked body: 78.4 N per box, g times
    # total mass, regardless of whether the recorded run passed its gate.
    t = intervals(states, raw, manifest['contact_max'])
    rows, _ = ordered_contacts(manifest, raw)
    keep = (t >= round(8/manifest['dt'])) & (np.linalg.norm(rows[:, 13:16], axis=1) > 1e-6)
    a, b = rows[keep, :2].astype(int).T
    floor = bodies + manifest['uld'].index(manifest['floor_path'])
    mask = (a == 0) & (b == floor)
    series = np.bincount(t[keep][mask], weights=rows[keep, 15][mask],
                         minlength=len(states) - 1)[round(8/manifest['dt']):]
    assert abs(series.mean() - 78.4*bodies) <= .05
