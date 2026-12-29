"""Offline occupancy audit of fixed S20 terminal samples, in container_link."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


PITCH = .02
ORIGIN = np.array([-.745, -.985, .53])
SHAPE = (80, 99, 75)
UPPER_BAND = slice(round(1.30/PITCH), round(1.58/PITCH))
ARM, TOOL, PAYLOAD = 1, 2, 4


def fractions(mask, active, states, sources, blocked):
    selected = mask & active
    n = int(selected.sum())
    counts = dict(cells=n)
    free = selected & (states == 1) & ~blocked
    for key, condition in (
        ('observed', free & (sources == 1)),
        ('verified', free & (sources == 4)),
        ('usable', free),
        ('unknown', states == 0),
        ('structure', sources == 3),
        ('sensor_hit', (states == 2) & (sources == 1)),
        ('closed', (states == 1) & blocked),
    ):
        count = int((selected & condition).sum())
        counts[key] = count
        counts[key + '_fraction'] = count/n if n else None
    return counts


def phase_report(bits, grid):
    return {part: fractions(bits & mask != 0, *grid)
            for part, mask in [('arm', ARM), ('wrist_tool', TOOL), ('payload', PAYLOAD),
                               ('loaded', ARM | TOOL | PAYLOAD), ('unloaded', ARM | TOOL)]}


def coverage(sweep, active, states, sources, blocked):
    if (sweep.ndim != 4 or not len(sweep) or sweep.dtype != np.uint8 or (sweep > 7).any()
            or any(a.shape != sweep.shape[1:] for a in (active, states, sources, blocked))
            or active.dtype != bool or blocked.dtype != bool or not active.any()
            or not np.isin(states[active], [0, 1, 2]).all()
            or (active & (states != 1) & ~blocked).any()
            or (active & (sources == 3) & (states != 2)).any()):
        raise ValueError('INCONSISTENT_GRID')
    grid = active, states, sources, blocked
    union = phase_report(np.bitwise_or.reduce(sweep, axis=0), grid)
    return dict(observed_fraction=union['loaded']['observed_fraction'],
                usable_fraction=union['loaded']['usable_fraction'], full_route=None,
                union=union, layers=[phase_report(bits, grid) for bits in sweep])


def pose(value):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(value['quaternion_xyzw']).as_matrix()
    matrix[:3, 3] = value['translation']
    return matrix


def bodies(robot):
    import trimesh
    from ament_index_python.packages import get_package_share_directory
    from luggage_planning.motion.offline_ik import _origin_of

    for link in robot.root.findall('link'):
        name = link.get('name')
        path = robot.path_to(name)
        if not path:
            continue
        for collision in link.findall('collision'):
            geometry, = collision.find('geometry')
            if geometry.tag == 'mesh':
                package, part = geometry.get('filename').removeprefix('package://').split('/', 1)
                mesh = trimesh.load_mesh(Path(get_package_share_directory(package))/part)
                mesh.apply_scale(np.fromstring(geometry.get('scale', '1 1 1'), sep=' '))
            elif geometry.tag == 'box':
                mesh = trimesh.creation.box(np.fromstring(geometry.get('size'), sep=' '))
            else:
                raise ValueError('UNSUPPORTED_COLLISION_GEOMETRY')
            xyz, rotation = _origin_of(collision)
            points = mesh.voxelized(PITCH/2).fill().points @ rotation.T + xyz
            group = TOOL if 'elfin_joint5' in path else ARM
            yield group, path, points


def mark(bits, points, flag):
    indices = np.floor((points - ORIGIN)/PITCH).astype(int)
    inside = np.all((indices >= 0) & (indices < bits.shape[::-1]), axis=1)
    x, y, z = indices[inside].T
    bits[z, y, x] |= flag


def rasterize(samples, robot_dir, request):
    from luggage_planning.motion.offline_ik import Urdf

    urdf = (robot_dir/'robot.urdf').read_bytes()
    if hashlib.sha256(urdf + (robot_dir/'robot.srdf').read_bytes()).hexdigest() != request['model_sha256']:
        raise ValueError('MODEL_MISMATCH')
    robot = Urdf(urdf.decode())
    shapes = list(bodies(robot))
    if not shapes:
        raise ValueError('NO_COLLISION_GEOMETRY')
    tool_path = robot.path_to('suction_contact_frame')
    box, = request['boxes']
    ct = np.linalg.inv(pose(request['geometry']['world_from_container']))
    if not np.allclose(box['dimensions_wdh'], [.55, .40, .25], atol=1.e-6, rtol=0):
        raise ValueError('BOX_SIZE_MISMATCH')
    sweep = np.zeros((4, *SHAPE), np.uint8)
    for i, segment in enumerate(samples.reshape(-1, 11, 14)):
        if (not np.isfinite(segment).all() or not np.all(segment[:, :7] == segment[0, :7])
                or not np.array_equal(segment[:, 7], np.arange(11))):
            raise ValueError('INVALID_TERMINAL_SAMPLES')
        index, layer, yaw, x, y, contact, gap = segment[0, :7]
        if (i != index or layer not in range(4) or yaw not in range(4)
                or contact not in range(len(box['contacts'])) or gap not in (.01, .015, .05)):
            raise ValueError('INVALID_TERMINAL_IDENTITY')
        bits = sweep[int(layer)]
        binding = box['contacts'][int(contact)]
        inverse = np.linalg.inv(pose(binding['box_from_tool']))
        orientation = Rotation.from_euler('z', yaw*np.pi/2).as_matrix()
        extent = np.abs(orientation) @ np.array([.57, .42, .25])
        for row in segment:
            q = row[8:]
            center = np.array([x, y, ORIGIN[2]+.25*layer+.125+gap+.002*row[7]])
            actual = ct @ robot.tcp(q, tool_path) @ inverse
            if (np.linalg.norm(actual[:3, 3]-center) > 2.e-6 or
                    np.linalg.norm(actual[:3, :3]-orientation) > 2.e-6):
                raise ValueError('SAMPLED_POSE_MISMATCH')
            lo = np.floor((center-extent/2-ORIGIN)/PITCH+1.e-8).astype(int)
            hi = np.ceil((center+extent/2-ORIGIN)/PITCH-1.e-8).astype(int)
            bounds = zip(np.maximum(lo, 0), np.minimum(hi, SHAPE[::-1]))
            bits[tuple(slice(a, b) for a, b in bounds)[::-1]] |= PAYLOAD
            for flag, path, points in shapes:
                transform = ct @ robot.tcp(q, path)
                mark(bits, points @ transform[:3, :3].T + transform[:3, 3], flag)
    return sweep


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def capacities(layout, trace):
    layers = []
    for i, item in enumerate(layout['layers']):
        count, rows = item['with_robot'], item['layout']
        if (type(count) is not int or count != len(rows)
                or any(len(r) != 16 or not np.isfinite(r).all() or r[0] != i or r[6] != 3 for r in rows)):
            raise ValueError('INVALID_STATIC_LAYER')
        layers.append(count)
    rows = [line.split() for line in trace.splitlines()]
    if (len(layers) != 6 or sum(layers) != layout['total'] or any(layers[4:])
            or any(len(r) != 20 or r[:2] != ['ok', str(i)] or not np.isfinite(list(map(float, r[2:]))).all()
                   or int(r[4]) not in range(4) or int(r[5]) not in range(4)
                   or int(r[6]) not in range(20) or float(r[7]) not in (.01, .015, .05)
                   for i, r in enumerate(rows))):
        raise ValueError('INCOMPLETE_LAYOUT_OR_TRACE')
    return layers[:4], len(rows)


def verify_inputs(receipt, identity, files):
    if (receipt['map_sha256'] != identity['source']['content_sha256']
            or receipt['request_id'] != identity['operation']['request_id']
            or receipt['sha256'] != {key: digest(path) for key, path in files.items()}):
        raise ValueError('SCAN_INPUT_MISMATCH')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input_dir', type=Path)
    parser.add_argument('grid', type=Path)
    parser.add_argument('reference', type=Path)
    parser.add_argument('--receipt', type=Path, required=True)
    parser.add_argument('--samples', type=Path)
    parser.add_argument('--layout', type=Path, required=True)
    parser.add_argument('--supported', type=Path, required=True)
    args = parser.parse_args()
    request = json.loads((args.input_dir/'input.json').read_bytes())
    identity = json.loads((args.input_dir/'identity.json').read_bytes())
    verify_inputs(json.loads(args.receipt.read_bytes()), identity,
                  dict(grid=args.grid, layout=args.layout, supported=args.supported,
                       request=args.input_dir/'input.json', scene=args.input_dir/'scene.cdr'))
    operation = identity['operation']
    if any(operation[k] != request[k] for k in ('request_id', 'model_sha256')):
        raise ValueError('REQUEST_IDENTITY')
    key = dict(model=operation['model_sha256'], geometry=operation['geometry_hash'],
               transform=request['geometry']['world_from_container'])
    if args.samples:
        data = args.samples.read_bytes()
        samples = np.loadtxt(data.splitlines(), ndmin=2)
        if samples.shape[1:] != (14,) or not len(samples):
            raise ValueError('EMPTY_SAMPLES')
        bits = rasterize(samples, args.input_dir.parent, request)
        with args.reference.open('xb') as file:
            np.savez_compressed(file, bits=bits, key=json.dumps(key),
                                samples=len(samples), sample_digest=hashlib.sha256(data).hexdigest())
    with np.load(args.reference) as reference, np.load(args.grid) as grid:
        if (key != json.loads(str(reference['key'])) or grid['active'].shape != SHAPE
                or reference['bits'].shape != (4, *SHAPE)
                or str(grid['map_sha256']) != identity['source']['content_sha256']):
            raise ValueError('REFERENCE_OR_MAP_MISMATCH')
        report = coverage(reference['bits'], grid['active'], grid['states'], grid['evid'], grid['recorded'])
        report.update(samples=int(reference['samples']), sample_digest=str(reference['sample_digest']))
        upper = grid['active'][UPPER_BAND]
        report['upper_unknown_fraction'] = int((upper & (grid['states'][UPPER_BAND] == 0)).sum())/int(upper.sum())
    layers, supported = capacities(json.loads(args.layout.read_bytes()), args.supported.read_text())
    report.update(map_sha256=identity['source']['content_sha256'], request_id=operation['request_id'],
                  static_layers=layers, supported_count=supported,
                  reference_sha256=digest(args.reference), receipt_sha256=digest(args.receipt))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
