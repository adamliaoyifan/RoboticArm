"""A copied world must retain the exact platform that physics and vision loaded."""
from copy import deepcopy
import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from luggage_newton.assets import APPROVED_PACKAGE, CARGO_MESH
from research.newton_scene import pickup_support
import newton_clock as clock


@pytest.fixture
def world(tmp_path, monkeypatch):
    original = tmp_path/'original'
    copy = tmp_path/'copy'
    (copy/'operation').mkdir(parents=True)
    launch = dict(resolved=dict(operation_run_dir=str(original/'operation')))
    (copy/'operation/launch.json').write_text(json.dumps(launch))
    assets = tmp_path/'assets'
    cargo = str(assets/CARGO_MESH)
    mesh = copy/'pickup_platform.stl'
    path = str(original/mesh.name)
    mesh.write_bytes(b'approved deck')
    pins = {path: clock.digest(mesh), cargo: 'a'*64}
    platform = dict(floor_path=path, sha256=pins, uld=[path], cargo=cargo, until_saturation=True,
                    release=[0., 1., 2., 0., 0., 0., 1.])
    hello = dict(loaded=pins.copy(), initial=platform['release'].copy(), assets_sha256=APPROVED_PACKAGE)
    approved = Mock(return_value=(deepcopy(platform), {}, mesh.read_bytes()))
    release = Mock()
    monkeypatch.setattr(pickup_support, 'platform_inputs', approved)
    monkeypatch.setattr(clock, 'require_release', release)
    return mesh, hello, platform, original, release, approved


@pytest.mark.parametrize('ms', [5, 10])
def test_relocated_world_uses_own_mesh_and_frozen_origin(world, ms):
    mesh, hello, platform, original, release, approved = world
    clock._check_platform(mesh.parent, hello, platform, ms)
    root = Path(platform['cargo']).parents[2]
    release.assert_called_once_with(root, APPROVED_PACKAGE)
    approved.assert_called_once_with(root, original, ms, None, allow_unregistered=True)
    assert not original.exists()


@pytest.mark.parametrize('fault', [
    'missing', 'symlink', 'empty', 'changed', 'rehashed', 'worker', 'unloaded',
    'unlisted', 'foreign', 'floor', 'initial', 'release', 'new_path', 'wrong_path',
])
def test_incomplete_or_substituted_platform_fails_before_sealing(world, fault):
    mesh, hello, platform, original, *_ = world
    key = platform['floor_path']
    if fault == 'missing':
        mesh.unlink()
    elif fault == 'symlink':
        mesh.symlink_to(mesh.rename(mesh.with_suffix('.other')))
    elif fault == 'empty':
        mesh.write_bytes(b'')
    elif fault in ('changed', 'rehashed'):
        mesh.write_bytes(b'substituted')
        if fault == 'rehashed':
            hello['loaded'][key] = platform['sha256'][key] = clock.digest(mesh)
    elif fault == 'worker':
        hello['loaded'][key] = '0'*64
    elif fault == 'unloaded':
        del hello['loaded'][key]
    elif fault == 'unlisted':
        del platform['sha256'][key]
    elif fault == 'foreign':
        hello['loaded']['foreign.stl'] = 'f'*64
    elif fault == 'floor':
        platform['uld'] = []
    elif fault == 'initial':
        hello['initial'][0] += 1.
    elif fault == 'release':
        platform['release'][1] += 1.
    else:
        path = str((original if fault == 'new_path' else mesh.parent)/(
            'other.stl' if fault == 'new_path' else mesh.name))
        platform.update(floor_path=path, uld=[path])
        for pins in (platform['sha256'], hello['loaded']):
            pins[path] = pins.pop(key)
    with pytest.raises(ValueError, match='PLATFORM_'):
        clock._check_platform(mesh.parent, hello, platform, 10)
