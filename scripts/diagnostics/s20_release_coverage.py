"""Measure a necessary wrist-distance condition. No support, IK or route authority."""
import argparse
import csv
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


def transform(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation.as_matrix()
    result[:3, 3] = translation
    return result


def model_bound(xml):
    joints = {el.attrib['name']: el for el in ET.fromstring(xml).findall('joint')}

    def origin(joint):
        el = joint.find('origin')
        rpy = np.fromstring(el.attrib['rpy'], sep=' ')
        return transform(Rotation.from_euler('xyz', rpy), np.fromstring(el.attrib['xyz'], sep=' '))

    chain = [joints[f'elfin_joint{i}'] for i in range(1, 7)]
    for joint in chain:
        assert joint.attrib['type'] == 'revolute'
        assert np.array_equal(np.fromstring(joint.find('axis').attrib['xyz'], sep=' '), [0, 0, 1])
    one, two, three, four, five, six = map(origin, chain)
    assert all(np.allclose(j[:3, 2], [0, 0, 1], atol=1e-14, rtol=0.) for j in (three, four))
    planar = [three, four, five]
    offset = two[:3, :3].T @ two[:3, 3]
    offset[2] += sum(m[2, 3] for m in planar)
    reach = np.linalg.norm(offset[:2]) + sum(np.linalg.norm(m[:2, 3]) for m in planar)
    radius = np.hypot(reach, offset[2]) + np.linalg.norm(six[:3, 3])
    wrist_from_tcp = np.eye(4)
    for name in ('elfin_end_joint', 'suction_panel_joint', 'suction_contact_frame_joint'):
        assert joints[name].attrib['type'] == 'fixed'
        wrist_from_tcp = wrist_from_tcp @ origin(joints[name])
    assert np.array_equal(one[:2, 3], [0, 0])
    return radius, one[2, 3], np.linalg.inv(wrist_from_tcp)


def wrist_offsets(box, tcp_from_wrist, world_rotation):
    offsets = []
    for grip in box['contacts']:
        g = grip['box_from_tool']
        box_from_tcp = transform(Rotation.from_quat(g['quaternion_xyzw']), g['translation'])
        offsets.append(world_rotation @ (box_from_tcp @ tcp_from_wrist)[:3, 3])
    return np.array(offsets)


def measure(config, box, model):
    radius, axis_height, tcp_from_wrist = model
    mount = config['pedestal']
    shoulder = np.array(mount['translation'], dtype=float)
    shoulder[2] += mount['size'][2] + axis_height
    container = next(t for t in config['static_transforms'] if t['child'] == 'container_link')
    rotation = Rotation.from_euler('xyz', container['rotation_rpy']).as_matrix()
    hull = config['container']['inner']
    floor = hull['floor_z']
    chamfer = hull['chamfer']
    assert chamfer['side'] == 'positive_y'
    for yaw in (0, 90, 180, 270):
        x, y, z = box['dimensions_wdh']
        if yaw % 180:
            x, y = y, x
        offsets = wrist_offsets(box, tcp_from_wrist, rotation @ Rotation.from_euler('z', yaw, degrees=True).as_matrix())
        for bottom in np.arange(floor, hull['ceiling_z'] - z - .05, .1):
            slope = min(1., (bottom - floor) / (chamfer['wall_z'] - floor))
            ymax = chamfer['floor_y'] + slope * (hull['width'] / 2 - chamfer['floor_y'])
            extent = (hull['length'] - x) / 2 - .02
            depth = np.linspace(-extent, extent, 21)
            lateral = np.linspace((y - hull['width']) / 2 + .02, ymax - y / 2 - .02, 31)
            u, v = np.meshgrid(depth, lateral)
            centers = np.stack((u, v, np.full_like(u, bottom + z / 2 + .05)), axis=-1)
            relative = centers @ rotation.T + container['translation'] - shoulder
            distance = np.linalg.norm(relative[:, :, None, :] + offsets, axis=-1)
            viable = (distance <= radius + .0001).sum(axis=-1)
            rescued = (distance[:, :, 0] > radius + .0001) & (viable > 0)
            yield [yaw, round(bottom, 6), extent, lateral[0], lateral[-1], len(offsets),
                   viable.size, int((viable > 0).sum()), int(rescued.sum()), int(viable.sum()),
                   *viable.T.ravel().tolist()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('stations', type=Path, nargs=2)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=False)
    inputs = {}

    def read(path):
        data = path.read_bytes()
        inputs[str(path)] = hashlib.sha256(data).hexdigest()
        return data

    receipt = json.loads(read(args.archive / 'P2/A/step01/box01/manifest.json'))
    model = model_bound(read(Path(receipt['result']['model_resources']['urdf'])))
    assert 1.71022 < model[0] < 1.71023
    summary = dict(scope=__doc__, radius_m=model[0], inputs=inputs, stations={})
    for station in args.stations:
        config = yaml.safe_load(read(station))
        assert station.stem not in summary['stations']
        stats = {}
        summary['stations'][station.stem] = stats
        with (args.output / (station.stem + '.csv')).open('x') as file:
            writer = csv.writer(file)
            writer.writerow(['case','yaw','bottom_z_container','half_span_x','min_y','max_y','contacts',
                             'positions','within_bound','first_contact_excluded_but_another_within','bindings_within',
                             *(f'x{x}y{y}' for x in range(21) for y in range(31))])
            for path in sorted(args.archive.glob('candidate/traditional_D14/*/decision/core_input.json')):
                label = path.parents[1].name
                box, = json.loads(read(path))['boxes']
                total = np.zeros(4, dtype=np.int64)
                for row in measure(config, box, model):
                    writer.writerow([label] + row)
                    total += row[6:10]
                stats[label] = dict(zip(('positions','within','other_grip','bindings'),map(int,total)))
        assert len(stats) == 14
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    main()
