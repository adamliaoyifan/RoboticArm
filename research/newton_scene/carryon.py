"""Bind the two SDF names to one frozen, metre-scale carryon solid."""

import argparse
from dataclasses import dataclass, field
from hashlib import sha256
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
MODELS = Path('src/luggage_description/models')
SDF_DIR = Path('research/newton_scene/fixtures/carryon')
SDF = {
    'suitcase_carryon': 'f009bb3324f8af74325924cfc96237de845409a80f3d4c583cb50b1553026a84',
    'suitcase_loafbrr_small': 'fafab57407551bc6590618e7404b61a957d37dde448d0940beece7b0cbb607da',
}
DAE = Path('suitcase_loafbrr_small/meshes/suitcase.dae')
DAE_SHA = 'ec79a77d48dad3857e281c36a977ccf6d81d8adba2022e552bf8481ad511e19e'
PNG_SHA = '3055bddb9da142de9c67a81a5d181f68818a6c1ff24e6f20d3b05649f97e69dc'
SOLID = Path('cargo/suitcase_carryon.stl')
SOLID_SHA = 'cad2b373119d574afc1ab587fd9051dfc4d8ca0bf76ef25e8fb16bfad50fc6bb'


@dataclass
class RigidState:
    position_m: np.ndarray = field(default_factory=lambda: np.zeros(3))
    orientation_xyzw: np.ndarray = field(default_factory=lambda: np.array([0., 0., 0., 1.]))
    linear_m_s: np.ndarray = field(default_factory=lambda: np.zeros(3))
    angular_rad_s: np.ndarray = field(default_factory=lambda: np.zeros(3))


@dataclass
class Instance:
    instance_id: str
    generation: int
    asset_sha256: str
    state: RigidState = field(default_factory=RigidState)


def inventory(root, relative, expected):
    path = root / relative
    if path.resolve() != path:
        raise ValueError(f'Unexpected asset path {path}')
    data = path.read_bytes()
    digest = sha256(data).hexdigest()
    if digest != expected:
        raise ValueError(f'Changed material or mesh input {path}')
    return dict(path=str(relative), sha256=digest, bytes=len(data))


def read_sdf(name):
    path = SDF_DIR / f'{name}.sdf'
    model = ElementTree.parse(ROOT / path).find('model')
    link = model.find('link')
    if model.get('name') != name or link.get('name') != 'suitcase_link':
        raise ValueError(f'{name} frame')
    if model.findall('.//pose'):
        raise ValueError(f'{name} pose')
    for role in ('visual', 'collision'):
        mesh = link.find(f'{role}/geometry/mesh')
        if mesh.findtext('uri') != f'model://{DAE}':
            raise ValueError(f'{name} {role} uri')
        if list(map(float, mesh.findtext('scale').split())) != [1, 1, 1]:
            raise ValueError(f'{name} {role} scale')
    mass = float(link.findtext('inertial/mass'))
    if mass != 8:
        raise ValueError(f'{name} mass')
    inertia = {node.tag: float(node.text) for node in link.find('inertial/inertia')}
    if inertia != dict(ixx=.148333, iyy=.243333, izz=.308333, ixy=0, ixz=0, iyz=0):
        raise ValueError(f'{name} inertia')
    ode = link.find('collision/surface/friction/ode')
    mu = float(ode.findtext('mu'))
    if mu != .6 or float(ode.findtext('mu2')) != mu:
        raise ValueError(f'{name} friction')
    return dict(mass=mass, inertia=inertia, mu=mu), inventory(ROOT, path, SDF[name])


def build(assets):
    assets = assets.resolve()
    sources = {}
    properties, sources['suitcase_carryon'] = read_sdf('suitcase_carryon')
    alias, sources['suitcase_loafbrr_small'] = read_sdf('suitcase_loafbrr_small')
    if properties != alias:
        raise ValueError('Alias physics differ')
    dae = inventory(ROOT, MODELS / DAE, DAE_SHA)
    texture = inventory(ROOT, (MODELS / DAE).with_suffix('.png'), PNG_SHA)
    xml = ElementTree.parse(ROOT / dae['path'])
    unit = xml.find('./{*}asset/{*}unit')
    metres = float(unit.get('meter')) if unit is not None else 1.0
    axis = xml.findtext('./{*}asset/{*}up_axis')
    if (metres != 1 or axis != 'Z_UP' or
            xml.findtext('.//{*}image/{*}init_from') != Path(texture['path']).name):
        raise ValueError('DAE unit, axis or texture')
    solid = inventory(assets, SOLID, SOLID_SHA)
    mesh = trimesh.load_mesh(assets / SOLID)
    visual = trimesh.load_mesh(ROOT / dae['path'])
    if (not np.allclose(mesh.extents, [.55, .40, .25], atol=1e-6, rtol=0)
            or not np.allclose(mesh.bounds, visual.bounds, atol=1e-6, rtol=0)):
        raise ValueError('carryon dimensions')
    # Both SDFs omit inertial pose, so the COM is at the link origin.
    return dict(aliases=list(SDF), sources=sources, sdf=properties, com_local_m=[0., 0., 0.],
                frame='suitcase_link', unit_m=metres, up_axis=axis, size=mesh.extents.round(6).tolist(),
                dae=dae, texture=texture, assets=str(assets), solid=solid, solid_sha256=solid['sha256'])


def load_asset(path):
    asset = json.loads(path.read_text())
    if asset != build(Path(asset['assets'])):
        raise ValueError('Changed carryon manifest')
    return asset


def instantiate(asset, instance_ids, generation):
    if len(set(instance_ids)) != len(instance_ids):
        raise ValueError('Repeated instance ID')
    root = Path(asset['assets'])
    solid = inventory(root, SOLID, SOLID_SHA)
    if asset['solid'] != solid or asset['solid_sha256'] != SOLID_SHA:
        raise ValueError('Unregistered carryon solid')
    meshes = {SOLID_SHA: trimesh.load_mesh(root / SOLID)}
    bodies = [Instance(key, generation, SOLID_SHA)
              for key in instance_ids]
    return meshes, bodies


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assets', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = build(args.assets)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
