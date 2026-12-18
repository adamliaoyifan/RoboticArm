"""Bind one carryon and approved ULD components to frozen N01 controls.

Generate the equivalent 01 inventory with --assets E --out candidate.json.
Use --archive only for independent review of the original 04-rebase traces.
The caller supplies the reviewed file's SHA256 separately to both entry points.
"""
import argparse
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path


# Relative path and binary SHA256 of each frozen manifest, in path order.
FROZEN = '41f3296bbfabfbe590e102db03792982ab60648aa1e64504f594b27f74943a2e'
ARCHIVE = '31fd16801f4d360c75504204107c4a2be5051c222a3746a56ef3c46859df488a'
CARGO = 'cad2b373119d574afc1ab587fd9051dfc4d8ca0bf76ef25e8fb16bfad50fc6bb'
ALIASES = ('suitcase_carryon.stl', 'suitcase_loafbrr_small.stl')
# Metres and xyzw. The current mesh backend accepts only baked transforms.
IDENTITY = [0, 0, 0, 0, 0, 0, 1]
KERNELS = dict(single='45f70148c5149b674f3002cc6e891a741162fa544f7c83b8d9f4269efa84b0a6',
               stack='e71a8bff001c547b69cc0b1e08002b3ea4c0861642f0d3284f2c8cebabf79648',
               integrator='553979cd63964836e36cc4e231282dc21084030f6a8a57cd8a94d70f39a88bac')


# Staged-capacity kernels keyed by f"{bodies}-{cargo_shapes[0]}". The "0"
# entries are the vertical stack studies (dynamic cargo first, floor last):
# layers 1-3 from the horizontal N01 registration, layers 4-6 from the
# on-disk kernel.sha256 recorded identically in stack-margin-01/alt50 and
# p01-production/physics/alt30 (+alt30fast). The "64" entries are the
# frozen static-first N01 layout (64 ULD solids); no 4+ body pin exists
# for that layout.
ROLE_KERNELS = {
    '1-0': 'e55e3e5aaf02fd2e23fdd86c3aa124b36c6ef2ff14bd3dd09b61a8f9262d5bdd',
    '1-64': '81e9c3cf9b37cea57433b263059ea319553e1ee60d3c1a66c6627205fd16c133',
    '2-0': 'a1f6cfc0fbbb8ed377b5cc7e34af8980b2e458c8f9c38f051b18cbf81ff0a9d8',
    '2-64': '4c1d4f79c9cc76753883dd5f698992c2de651fa566709393140d8aa8fa8575d6',
    '3-0': '61918e1270cf0fee7b3ae96b29bfd404db7205cc564d176f44d508e4ce53014d',
    '3-64': '81397b575411f097c02c05ec0599734c794e2e5bd4412dc527e91e94d1d73867',
    '4-0': '50f3bcb0295daae937e46408ae2b3a36ad2129c00292275980a4886957c6bae4',
    '5-0': 'e0505bf9cd63294d589bd9a88280aeb91da55e5c5f1325fa84707102f5d89f2a',
    '6-0': 'e011d9a311392801602c11426d849f36b60790cd531cd35273b2fbd9868d38d2',
    'contacts_patch': '7444071d8d1ebeaa4f2ad7ffa8c76c5cd0f7db3d0aa6abe041d35172ea46b404',
}


def registration(files, n, static_first):
    start = len(files['uld']) if static_first else 0
    return dict(instances=[f'carryon-{i}' for i in range(n)], static_first=static_first,
                cargo_shapes=list(range(start, start+n)), common_anchors=n > 1)


def registered_kernels(info):
    count = len(info['instances'])
    key = f"{count}-{info['cargo_shapes'][0]}"
    if key not in ROLE_KERNELS:
        raise ValueError(f'unregistered staged capacity {key}')
    result = dict(kernel=ROLE_KERNELS[key], integrator=KERNELS['integrator'])
    if count > 1:
        result['contacts_patch'] = ROLE_KERNELS['contacts_patch']
    return result


CONTROLS = ('frame', 'case', 'dt', 'gravity_m_s2', 'floor_box', 'mass_kg', 'inertia_kg_m2',
            'mu', 'gap_m', 'solver', 'device', 'contact_max', 'iterations')


def checked_bytes(path, expected):
    data = path.read_bytes()
    if sha256(data).hexdigest() != expected:
        raise ValueError(f'SHA256 mismatch for {path}')
    return data


def frozen_inputs(assets):
    paths = [*assets.glob('kamino-cut/drops/*/manifest.json'),
             *assets.glob('kamino-cut/boundary/*/manifest.json'),
             *(assets/'thin-step'/case/'manifest.json' for case in ('minusY', 'jambMinus')),
             assets/'uld-cut/manifest.json']
    digest = sha256()
    records = {}
    for path in sorted(paths):
        data = path.read_bytes()
        digest.update(str(path.relative_to(assets)).encode())
        digest.update(sha256(data).digest())
        records[path.parent] = json.loads(data)
    if digest.hexdigest() != FROZEN:
        raise ValueError('changed 01 fixtures or CAD sources')
    solids = records.pop(assets/'uld-cut')['solids']
    return records, {item['part']: item for item in solids}


def equivalent(assets, solids, archive):
    cargo = dict(role='cargo', part='carryon', component=0, local_pose=IDENTITY,
                 path=str(assets/'cargo'/ALIASES[0]), source=CARGO, sha256=CARGO)
    components = [cargo]
    for part, item in solids.items():
        components.append(dict(role='floor' if part == 'floor' else 'uld', part=part,
                               component=0, local_pose=IDENTITY, source=item['sha256'],
                               path=str(assets/'uld-cut'/item['file']), sha256=item['sha256']))
    return dict(frozen_sha256=FROZEN, kernels=KERNELS, archive=archive, components=components)


def contact_assets(assets, solids, components, archive):
    """Each source has contiguous component IDs. Only the pinned list approves splits."""
    paths = {}
    groups = {}
    for row in components:
        path = row['path']
        part, index = row['part'], row['component']
        if (str(Path(path).resolve(strict=True)) != path or path in paths
                or row['local_pose'] != IDENTITY or type(index) is not int or index < 0):
            raise ValueError(f'invalid path, transform or component for {part}')
        if part == 'carryon':
            if path not in [str(assets/'cargo'/alias) for alias in ALIASES] or row['sha256'] != CARGO:
                raise ValueError('unapproved carryon')
            role, source = 'cargo', CARGO
        else:
            if part not in solids or (part != 'floor' and type(part) is not int):
                raise ValueError(f'unknown CAD part {part}')
            role = 'floor' if part == 'floor' else 'uld'
            item = solids[part]
            source = item['sha256']
            original = str(assets/'uld-cut'/item['file'])
            if archive or role == 'floor' or Path(path).is_relative_to(assets):
                if path != original or row['sha256'] != source or index:
                    raise ValueError(f'changed frozen component {part}')
        if row['role'] != role or row['source'] != source:
            raise ValueError(f'wrong role or source for {part}')
        group = groups.setdefault(part, {})
        if index in group:
            raise ValueError(f'duplicate component for {part}')
        checked_bytes(Path(path), row['sha256'])
        paths[path] = row['sha256']
        group[index] = path
    if groups.keys() != {*solids, 'carryon'} or len(groups['carryon']) != 1:
        raise ValueError('missing or extra input parts')
    for part, group in groups.items():
        if set(group) != set(range(len(group))):
            raise ValueError(f'missing component for {part}')
    # Preserve the existing backend registration contract independent of JSON order.
    uld = [groups[part][i] for part in sorted(set(solids) - {'floor'})
           for i in range(len(groups[part]))]
    return dict(cargo=groups['carryon'][0], uld=[*uld, groups['floor'][0]], sha256=paths)


@dataclass
class Candidate:
    pin: str
    fixtures: dict
    files: dict
    archive: dict | None
    floor_path: str | None = None
    static_first: bool = False

    def inputs(self, reference):
        if reference not in self.fixtures:
            raise ValueError(f'unknown frozen fixture {reference}')
        original = self.fixtures[reference]
        fields = ('release', 'steps') if 'release' in original else (
            'first_pose', 'lower_pose', 'axis', 'segments')
        controls = {k: original[k] for k in fields + CONTROLS}
        if self.floor_path:
            count = 2 if original['case'] == 'stack' else 1
            controls.update(registration(self.files, count, self.static_first), floor_path=self.floor_path)
        return dict(controls, **self.files, candidate_sha256=self.pin)

    def verify(self, path, info, reference, guide, *, running=False):
        expected = self.inputs(reference)
        original = self.fixtures[reference]
        kind = 'stack' if original['case'] == 'stack' else 'single'
        kernels = dict(kernel=KERNELS[kind], integrator=KERNELS['integrator'])
        if self.floor_path:
            from .shape_roles import canonical_ids
            kernels = registered_kernels(expected)
            expected['shape_receipt'] = json.loads((path/'runtime.json').read_bytes())['shape_receipt']
            canonical_ids(expected)
        if guide:
            expected['segments'] = expected['segments'][-1:]
        expected.update(status='running' if running else 'complete', capture_complete=not running,
                        exit=0, dirty_count=0,
                        guide=guide, swept_contacts=True, keep_separated=True,
                        hardware='NVIDIA GeForce RTX 5090', source=str(reference),
                        newton=original['newton'], warp=original['warp'])
        if self.archive is not None:
            # Pre-receipt runs are admissible only as the original, hashed evidence.
            suffix = 'npz' if 'release' in original else 'bin'
            for name in ('manifest.json', f'steps.{suffix}', f'contacts.{suffix}',
                         'kernel.sha256', 'integrator.sha256'):
                file = path/name
                checked_bytes(file, self.archive.get(file))
            del expected['candidate_sha256']
            expected.update({k: original[k] for k in ('cargo', 'uld', 'sha256')})
            if original['uld'] != self.files['uld']:
                raise ValueError('archived assembly differs from candidate')
            checked_bytes(Path(original['cargo']), CARGO)
        else:
            for file, digest in self.files['sha256'].items():
                checked_bytes(Path(file), digest)
            receipt = json.loads((path/'runtime.json').read_bytes())
            expected.update(loaded=self.files['sha256'], kernels=kernels)
            for key in ('loaded', 'kernels', 'candidate_sha256', 'newton', 'warp', 'hardware'):
                if receipt.get(key) != expected[key]:
                    raise ValueError(f'wrong runtime {key} in {path}')
        for key, value in expected.items():
            if key not in info or info[key] != value:
                raise ValueError(f'changed {key} in {path}')
        for name, digest in kernels.items():
            if (path/f'{name}.sha256').read_text().strip() != digest:
                raise ValueError(f'changed {name} in {path}')


def add_arguments(parser):
    parser.add_argument('--candidate-manifest', type=Path)
    parser.add_argument('--candidate-sha256')


def load(args, review_root=None):
    path, pin = args.candidate_manifest, args.candidate_sha256
    if path is None and pin is None:
        return None
    if path is None or not pin:
        raise ValueError('supply both --candidate-manifest and --candidate-sha256')
    data = json.loads(checked_bytes(path, pin))
    if (data['frozen_sha256'] != FROZEN or data['kernels'] != KERNELS
            or type(data['archive']) is not bool):
        raise ValueError('unexpected fixtures, kernels or archive mode')
    assets = args.assets.resolve()
    fixtures, solids = frozen_inputs(assets)
    files = contact_assets(assets, solids, data['components'], data['archive'])
    archive = None
    if data['archive']:
        if review_root is None:
            raise ValueError('archived evidence is review-only')
        root = review_root.parent
        listing = checked_bytes(root/'evidence.sha256', ARCHIVE)
        archive = {root/name: digest for digest, name in
                   (line.split('  ', 1) for line in listing.decode().splitlines())}
    floor = None
    if 'role_kernels' in data:
        if (data['role_kernels'] != ROLE_KERNELS or data['archive'] or len(files['uld']) != 64
                or data['support']['scope'] != 'horizontal-N01'):
            raise ValueError('invalid multi-body registration')
        floor, = [c['path'] for c in data['components'] if c['role'] == 'floor']
    return Candidate(pin, fixtures, files, archive, floor)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assets', type=Path, required=True)
    parser.add_argument('--archive', action='store_true')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    assets = args.assets.resolve()
    _, solids = frozen_inputs(assets)
    data = equivalent(assets, solids, args.archive)
    contact_assets(assets, solids, data['components'], args.archive)
    with args.out.open('x') as stream:
        print(json.dumps(data, indent=2), file=stream)
