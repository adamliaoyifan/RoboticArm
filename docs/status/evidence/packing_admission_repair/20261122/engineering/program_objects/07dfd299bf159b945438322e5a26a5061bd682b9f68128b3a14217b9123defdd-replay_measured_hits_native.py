#!/usr/bin/env python3
"""Replay compatible measured endpoints through native occupancy and surface.

Each endpoint is an isolated controlled acquisition. It does not reconstruct
the original full-cloud update sequence, log odds or unique historic cause.
Both native endpoint-discretization modes are explicit, not guessed run config.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[6]/'src/luggage_planning'))
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import canonical, read_object

p = argparse.ArgumentParser()
p.add_argument('--trace', type=Path, required=True)
p.add_argument('--store', type=Path, required=True)
p.add_argument('--cli', type=Path, required=True)
p.add_argument('--out', type=Path, required=True)
a = p.parse_args()
a.out.mkdir(parents=True, exist_ok=False)
trace = json.loads(a.trace.read_text())
snapshot = read_object(a.store, trace['snapshot'])
descriptor = snapshot['surface']['geometry_descriptor']
geometry = a.out/'geometry.yaml'
geometry.write_text(json.dumps(dict(schema='uld_geometry_export_v1',
    descriptor_json=canonical(descriptor).decode(),
    descriptor_sha256=hashlib.sha256(canonical(descriptor)).hexdigest())))
Rwc = rotation(trace['world_from_container']['quaternion_xyzw'])
twc = np.array(trace['world_from_container']['translation'])
results = []
for target in trace['targets']:
    sample = next(s for s in target['samples'] if s['qualified_compatible'])
    Rws = rotation(sample['world_from_sensor']['quaternion_xyzw'])
    tws = np.array(sample['world_from_sensor']['translation'])
    rotation_cs = Rwc.T@Rws
    translation_cs = Rwc.T@(tws-twc)
    x, y, iz = target['index']
    for discretize in (False, True):
        directory = a.out/f'cell_{x}_{y}_{iz}_discretize_{int(discretize)}'
        directory.mkdir()
        config = directory/'config.yaml'
        config.write_text(json.dumps(dict(resolution_m=snapshot['volume']['resolution'],
            depth_z_min_m=.1, depth_z_max_m=6., clock_domain='controlled-replay',
            discretize_endpoints=discretize)))
        commands = [dict(op='integrate', sensor_id='livox', observation_id=sample['stamp_ns'],
            optical_frame=sample['frame'], clock_domain='controlled-replay',
            geometry_hash=descriptor['geometry_hash'], epoch=1, stamp_ns=sample['stamp_ns'],
            lidar_xyz=True, points_m=[sample['sensor_point']],
            transform=dict(stamp_ns=sample['stamp_ns'], translation=translation_cs.tolist(),
                           rotation=rotation_cs.ravel().tolist())),
            dict(op='acquire', now_ns=sample['stamp_ns']),
            dict(op='cells', begin=[x,y,iz], end=[x+1,y+1,iz+1]), dict(op='surface')]
        command_file, response_file = directory/'commands.yaml', directory/'responses.yaml'
        command_file.write_text(json.dumps(commands))
        argv = [str(a.cli.resolve()), '--geometry', str(geometry), '--config', str(config),
                '--commands', str(command_file), '--out', str(response_file)]
        process = subprocess.run(argv, capture_output=True, text=True, timeout=30)
        (directory/'execution.json').write_text(json.dumps(dict(argv=argv, exit=process.returncode,
            stdout=process.stdout, stderr=process.stderr, source_sample=sample), indent=2)+'\n')
        if process.returncode:
            raise RuntimeError('NATIVE_CONTROL_FAILED:'+str(directory))
        value = yaml.safe_load(response_file.read_text())
        cell = value[2]['data']['cells'][0]
        column = next(c for c in value[3]['data'] if c['x']==x and c['y']==y)
        actual_height = column['top_z']-descriptor['floor_z']
        if cell['state'] != 'occupied' or abs(actual_height-.02) > 1e-12:
            raise AssertionError(dict(cell=cell, column=column))
        results.append(dict(index=target['index'], discretize_endpoints=discretize,
            measured_height_m=sample['container_point'][2]-descriptor['floor_z'],
            native_surface_height_m=actual_height, actual_state=cell['state'],
            source_cloud_sha256=sample['cloud_sha256'], source_point_index=sample['point_index']))
summary = dict(scope='isolated compatible measured endpoint controls; not historic map reconstruction',
    snapshot=trace['snapshot'], acquisitions=len(results), results=results)
(a.out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
print(json.dumps(dict(acquisitions=len(results), all_expected=True)))
