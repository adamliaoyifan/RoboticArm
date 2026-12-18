#!/usr/bin/env python3
"""Exercise measured XYZ/optical input and voxel-top semantics through native CLI.

This is a sensor fixture, not observed deployment data. Every control writes its
input and native response when OBSERVER_INPUT_EVIDENCE_DIR is supplied.
"""
import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import yaml


def run_controls(cli, root):
    descriptor = dict(schema_version=1, frame_id='container_link', geometry_hash='input-fixture',
                      length=.8, width=.8, floor_z=.53, ceiling_z=1.53)
    canonical = json.dumps(descriptor, sort_keys=True, separators=(',', ':'))
    geometry = root / 'geometry.yaml'
    geometry.write_text(json.dumps(dict(schema='uld_geometry_export_v1', descriptor_json=canonical,
                                       descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest())))
    config = root / 'config.yaml'
    config.write_text(json.dumps(dict(resolution_m=.02, depth_z_min_m=.1, depth_z_max_m=6.,
                                     clock_domain='fixture', discretize_endpoints=False)))

    def frame(**updates):
        value = dict(op='integrate', sensor_id='fixture', observation_id='1', optical_frame='sensor',
                     clock_domain='fixture', geometry_hash='input-fixture', epoch=1, stamp_ns=1000,
                     transform=dict(stamp_ns=1000, translation=[0., 0., .83],
                                    rotation=[1, 0, 0, 0, 1, 0, 0, 0, 1]),
                     points_m=[[.03, .03, -.29]])
        value.update(updates)
        return value

    def case(name, commands, config_error=None):
        folder = root / name
        folder.mkdir()
        command_file, response_file = folder/'commands.yaml', folder/'responses.yaml'
        command_file.write_text(json.dumps(commands))
        argv = [str(cli), '--geometry', str(geometry), '--config', str(config),
                '--commands', str(command_file), '--out', str(response_file)]
        process = subprocess.run(argv, capture_output=True, text=True)
        (folder/'execution.json').write_text(json.dumps(dict(argv=argv, exit=process.returncode,
            stdout=process.stdout, stderr=process.stderr), indent=2))
        if config_error:
            assert process.returncode == 3 and process.stderr.strip() == config_error, process.stderr
            return
        assert process.returncode == 0, (name, process.stderr,
                                        response_file.read_text() if response_file.exists() else '')
        return yaml.safe_load(response_file.read_text())

    results = {}
    value = case('optical_negative_z', [frame(expect_status='NO_VALID_POINTS')])
    assert value[0]['accepted_points'] == 0
    value = case('lidar_negative_z', [frame(lidar_xyz=True)])
    assert value[0]['hit_keys'] == 1 and value[0]['accepted_points'] == 1
    results['modality'] = 'pass'

    # Terminal means "no cargo hit", never clearing its own endpoint cell.
    value = case('structure_terminal', [frame(lidar_xyz=True, structure_terminal=[1]),
        dict(op='acquire', now_ns=1000), dict(op='cells', begin=[21,21,0], end=[22,22,1])])
    assert value[0]['hit_keys'] == 0 and value[0]['free_keys'] > 0
    assert value[2]['data']['cells'][0]['state'] == 'unknown'
    value = case('ordinary_terminal', [frame(lidar_xyz=True, structure_terminal=[0])])
    assert value[0]['hit_keys'] == 1
    results['terminal_semantics'] = 'pass'

    for name, labels, expected in [('label_range', [2], 'INVALID_STRUCTURE_TERMINAL'),
                                   ('label_length', [0,1], 'INVALID_STRUCTURE_TERMINALS')]:
        value = case(name, [frame(lidar_xyz=True, structure_terminal=labels, expect_status=expected)])
        assert value[0]['status'] == expected
    value = case('labels_on_optical', [frame(structure_terminal=[1],
                                           expect_status='INVALID_STRUCTURE_TERMINALS')])
    results['invalid_labels'] = 'pass'

    # Same observation identity with changed modality is a conflict, not replay.
    first = frame(points_m=[[.03,.03,.2]])
    second = copy.deepcopy(first)
    second.update(lidar_xyz=True, expect_status='CONFLICT')
    value = case('modality_identity', [first, second])
    assert value[1]['status'] == 'CONFLICT'
    results['modality_identity'] = 'pass'

    # No special exemption for floor cells: exact input height and conservative
    # voxel upper face are different values. Inspect actual native surface.
    for name, height, iz in [('exact_floor', 0., 0), ('inside_bottom_voxel', .005, 0),
                             ('raised_obstacle', .025, 1)]:
        point = frame(lidar_xyz=True, points_m=[[.03,.03,.53+height-.83]])
        value = case(name, [point, dict(op='acquire', now_ns=1000), dict(op='surface'),
                           dict(op='cells', begin=[21,21,iz], end=[22,22,iz+1])])
        assert value[3]['data']['cells'][0]['state'] == 'occupied'
        column = next(c for c in value[2]['data'] if c['x']==21 and c['y']==21)
        assert abs(column['top_z']-(.53+(iz+1)*.02)) < 1e-12
        results[name] = dict(measured_height_m=height, voxel_z=iz,
                             surface_height_m=column['top_z']-.53)
    # Same sensor rays under the calibrated floor policy. A grazing ray
    # 4 mm above the floor can be much farther than half a range bin away.
    original = config.read_text()
    calibrated = dict(json.loads(original), lidar_ray_policy='bounded_surface',
                      lidar_floor_range_error_m=.005)
    config.write_text(yaml.safe_dump(calibrated))
    for name, x, dz, expected in [
            ('floor', .03, 0., 'free'), ('rounded', .03, .004, 'free'),
            ('thin', .03, .006, 'occupied'), ('grazing', .35, .004, 'occupied')]:
        ix = int((x+.4)/.02)
        value = case('calibrated_'+name, [
            frame(lidar_xyz=True, points_m=[[x,.03,.53+dz-.83]]),
            dict(op='acquire', now_ns=1000), dict(op='surface'),
            dict(op='cells', begin=[ix,21,0], end=[ix+1,22,1])])
        assert value[3]['data']['cells'][0]['state'] == expected, name
        column = next(c for c in value[2]['data'] if c['x']==ix and c['y']==21)
        assert column['has_occupied'] == (expected == 'occupied')
    value = case('mixed_returns', [frame(lidar_xyz=True,
        points_m=[[.03,.03,-.3],[.03,.03,-.29]]), dict(op='acquire', now_ns=1000),
        dict(op='cells', begin=[21,21,0], end=[22,22,1])])
    assert value[2]['data']['cells'][0]['state'] == 'occupied'
    # Repeated floor terminals cannot erase an earlier bottom-layer obstacle.
    frames = []
    for stamp in range(1000, 1006):
        observation = frame(lidar_xyz=True, observation_id=str(stamp), stamp_ns=stamp,
                            points_m=[[.03,.03,-.29 if stamp == 1000 else -.3]])
        observation['transform']['stamp_ns'] = stamp
        frames.append(observation)
    value = case('prior_obstacle', frames + [dict(op='acquire', now_ns=1005),
        dict(op='cells', begin=[21,21,0], end=[22,22,1])])
    assert value[-1]['data']['cells'][0]['state'] == 'occupied'

    # A different surveyed floor and a sloping wall inside the lowest voxel.
    original_geometry = geometry.read_text()
    shifted = dict(descriptor, floor_z=.61,
                   chamfer=dict(side='positive_y', floor_y=.03, wall_y=.4, wall_z=.98))
    canonical = json.dumps(shifted, sort_keys=True, separators=(',', ':'))
    geometry.write_text(json.dumps(dict(schema='uld_geometry_export_v1', descriptor_json=canonical,
                                       descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest())))
    value = case('chamfer', [frame(lidar_xyz=True, points_m=[[.03,.031,-.218],[-.03,.01,-.218]]),
        dict(op='acquire', now_ns=1000), dict(op='cells', begin=[21,21,0], end=[22,22,1]),
        dict(op='cells', begin=[18,20,0], end=[19,21,1])])
    assert value[2]['data']['cells'][0]['state'] == 'occupied'
    assert value[3]['data']['cells'][0]['state'] == 'free'
    geometry.write_text(original_geometry)
    for error in (0., -.001, .02):
        config.write_text(yaml.safe_dump(dict(calibrated, lidar_floor_range_error_m=error)))
        case('invalid_floor_'+str(error), [], 'INVALID_LIDAR_FLOOR_RANGE_ERROR')
    config.write_text(original)
    results['calibrated_floor'] = 'pass'

    def scan(stamp, points, epoch=1):
        return frame(lidar_xyz=True, epoch=epoch, observation_id=str(stamp), stamp_ns=stamp,
                     transform=dict(stamp_ns=stamp, translation=[.01, .01, 1.38],
                                    rotation=[1, 0, 0, 0, 1, 0, 0, 0, 1]), points_m=points)

    hit = [[0., 0., -.34]]
    contested = [[0., 0., -.65], [.04, 0., -.34], [-.04, 0., -.34],
                 [0., .04, -.34], [0., -.04, -.34]]
    cells = dict(op='cells', begin=[20, 20, 25], end=[21, 21, 26])

    def sequence(epoch):
        return [scan(1, hit, epoch), *(scan(i, contested, epoch) for i in range(2, 6)),
                dict(op='acquire', now_ns=5), cells, scan(6, contested, epoch),
                dict(op='acquire', now_ns=6), cells]

    baseline = yaml.safe_load(config.read_text())
    checkpoint = dict(op='checkpoint', path=str(root/'recorded.checkpoint'))
    recorded = case('recorded', sequence(1) + [checkpoint])
    def states(rows):
        return [row['data']['cells'][0]['state'] for row in rows if row['op'] == 'cells']

    assert states(recorded) == ['free', 'free']

    def digest():
        return hashlib.sha256(geometry.read_bytes() + b'\n' + config.read_bytes() +
                              b'\nprobability-profile-v1').hexdigest()

    assert recorded[0]['config_digest'] == digest()

    bounded = dict(baseline, lidar_ray_policy='bounded_surface')
    config.write_text(yaml.safe_dump(bounded))
    refusal = 'RAY_POLICY_CHECKPOINT_UNSUPPORTED'
    save = dict(op='checkpoint', path=str(root/'bounded.checkpoint'), expect_status=refusal)
    restore = dict(op='restore', path=checkpoint['path'], expected_epoch=1, expect_status=refusal)
    data = case('bounded', [save, restore, frame(expect_status='BOUNDED_SURFACE_REQUIRES_LIDAR'),
                *sequence(1), save, dict(op='reset', expected_epoch=1), *sequence(2)])
    assert not Path(save['path']).exists()
    assert recorded[0]['config_digest'] != digest()
    assert states(data) == ['occupied', 'free', 'occupied', 'free']
    for row in data:
        if row['status'] == 'INTEGRATED':
            assert row['config_digest'] == digest()
        if row['op'] == 'acquire':
            assert row['identity']['config_digest'] == digest()
    for key, value, error in [
            ('discretize_endpoints', True, 'RAY_POLICY_REQUIRES_MEASURED_ENDPOINTS'),
            ('lidar_local_surface', True, 'CONFLICTING_LIDAR_SURFACE_POLICIES'),
            ('lidar_ray_policy', 'repeat', 'INVALID_LIDAR_RAY_POLICY')]:
        config.write_text(yaml.safe_dump({**bounded, key: value}))
        case('reject_' + key, [], error)
    config.write_text(yaml.safe_dump(bounded) + 'lidar_ray_policy: recorded\n')
    case('duplicate_policy', [], 'DUPLICATE_CONFIG_FIELD')
    results['bounded_surface'] = 'pass'
    (root/'summary.json').write_text(json.dumps(results, indent=2)+'\n')
    return results


def main():
    cli = Path(sys.argv[1]).resolve()
    directory = os.environ.get('OBSERVER_INPUT_EVIDENCE_DIR')
    if directory:
        root = Path(directory); root.mkdir(parents=True, exist_ok=False)
        result = run_controls(cli, root)
    else:
        with tempfile.TemporaryDirectory(prefix='observer-input-') as directory:
            result = run_controls(cli, Path(directory))
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
