"""Controls for the single carryon and the historical inventory boundary."""

import json
import os
from pathlib import Path
import shutil

import pytest

from research.newton_scene import carryon, settle


@pytest.fixture
def inputs(tmp_path, monkeypatch):
    frozen = Path(os.environ.get('E', carryon.ROOT / 'docs/status/evidence/newton-migration/01'))
    for name in ('suitcase_carryon', 'suitcase_loafbrr_small'):
        path = Path('src/luggage_gazebo/models') / name
        shutil.copytree(carryon.ROOT / path, tmp_path / path)
    monkeypatch.setattr(carryon, 'ROOT', tmp_path)
    assets = tmp_path / '01'
    (assets / 'cargo').mkdir(parents=True)
    for name in ('suitcase_carryon.stl', 'suitcase_vintage.stl', 'manifest.json'):
        shutil.copy(frozen / 'cargo' / name, assets / 'cargo')
    (assets / 'uld-cut').mkdir()
    shutil.copy(frozen / 'uld-cut/manifest.json', assets / 'uld-cut')
    return assets


def test_no_other_exports_required(inputs):
    (inputs / 'cargo/suitcase_vintage.stl').unlink()
    models = json.loads((inputs / 'cargo/manifest.json').read_text())['models']
    del models['suitcase_vintage']
    (inputs / 'cargo/manifest.json').write_text(json.dumps({'models': models}))
    with pytest.raises(ValueError, match='missing CAD acceptance'):
        settle.verified_inputs(inputs, kamino_cut=True)
    asset = carryon.build(inputs)
    assert asset['aliases'] == ['suitcase_carryon', 'suitcase_loafbrr_small']
    assert asset['size'] == [0.55, 0.4, 0.25]
    assert asset['sdf']['mass'] == 8
    assert asset['com_local_m'] == [0, 0, 0]
    assert asset['sdf']['mu'] == 0.6
    meshes, bodies = carryon.instantiate(asset, ['a', 'b', 'c'], generation=3)
    assert len(meshes) == 1
    assert [b.instance_id for b in bodies] == ['a', 'b', 'c']
    assert all(b.generation == 3 and len(meshes[b.asset_sha256].faces) == 1274 for b in bodies)
    bodies[0].state.position_m[0] = 5
    assert [b.state.position_m[0] for b in bodies] == [5, 0, 0]


@pytest.mark.parametrize('name,old,new,error', [
    ('suitcase_carryon', '8.0000', '7.0000', 'mass'),
    ('suitcase_loafbrr_small', '0.148333', '-0.148333', 'inertia'),
    ('suitcase_carryon', '1 1 1', '1 1 2', 'scale'),
    ('suitcase_carryon', '0.6', '0.5', 'friction'),
    ('suitcase_carryon', '<inertial>', '<inertial><pose>0 0 1 0 0 0</pose>', 'pose'),
    ('suitcase_carryon', 'meshes/', 'other/', 'uri'),
])
def test_sdf_change(inputs, name, old, new, error):
    path = carryon.ROOT / 'src/luggage_gazebo/models' / name / 'model.sdf'
    path.write_text(path.read_text().replace(old, new, 1))
    with pytest.raises(ValueError, match=error):
        carryon.build(inputs)


@pytest.mark.parametrize('suffix', ['png', 'dae', 'stl'])
def test_replaced_bytes(inputs, suffix):
    path = (inputs / 'cargo/suitcase_carryon.stl' if suffix == 'stl' else
            carryon.ROOT / f'src/luggage_gazebo/models/suitcase_loafbrr_small/meshes/suitcase.{suffix}')
    path.write_bytes(path.read_bytes() + b'changed')
    with pytest.raises(ValueError, match=suffix):
        carryon.build(inputs)


def test_identical_mesh_at_foreign_path(inputs):
    path = inputs / 'cargo/suitcase_carryon.stl'
    other = inputs / path.name
    path.rename(other)
    path.symlink_to(other)
    with pytest.raises(ValueError, match='path'):
        carryon.build(inputs)
