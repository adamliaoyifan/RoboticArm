"""Export a read-only directed review from R1948 and the controlled contact trials."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.placement_rotation import PlacementRotation
from luggage_description.suction_contact_model import load_suction_contact_model

from ..entry_diagnostics import identity
from ..entry_export import MODEL, SCENE
from ..held_scene import DESCRIPTION
from ..workload import AUTO, DIRECTIONS, sizes
from .export import CHECKPOINT, CONTENT, HERE, ORIGIN, bundle


def read(path):
    return json.loads(path.read_bytes())


def same(a, b):
    return np.allclose(a, b, atol=1e-9, rtol=0)


def millimetres(v):
    return np.round(np.asarray(v)*1000, 6).tolist()


def offset_records(folder, references, world):
    """Bind E1B's local +H grid to the frozen directional target and tool transform."""
    study = read(folder/'summary.json')
    contact = load_suction_contact_model(DESCRIPTION/'config/suction_contact_model.yaml')
    if (study['model'] != MODEL or references['model_sha256'] != MODEL
            or study['contact'] != contact.identity_hash or tuple(study['wdh']) != sizes()['carryon']):
        raise ValueError('Offset model mismatch')
    records = {}
    for name, item in study['observations'].items():
        ref = references['poses'][name]
        direction, label = name.split()
        pose, yaw = direction.split('-')
        target = item['target']
        axes = Rotation.from_quat(target['quaternion_xyzw']).as_matrix()
        rotation = PlacementRotation(math.radians(int(yaw)), pose in ('WHD', 'HWD'))
        if (item['scope'] != 'pre_pick_hypothesis' or item['execution_permit']
                or int(yaw) != item['yaw_deg'] or pose != rotation.pose_id
                or not same(axes, Rotation.from_quat(rotation.quaternion()).as_matrix())
                or not same(millimetres(target['translation']), ref['center_mm'])):
            raise ValueError('Offset target mismatch')
        tool = np.array(ref['tool'])
        with np.load(folder/(name+'.npz')) as trace:
            wd = trace['offsets_wd_m']
            tools = tool[:3, 3] + wd @ (world @ axes[:, :2]).T
            if (not same(trace['tool_xyz_m'], tools) or not same(wd[0], [0, 0])
                    or not same(Rotation.from_quat(trace['quaternion']).as_matrix(), tool[:3, :3])):
                raise ValueError('Shifted tool mismatch')
            keep = np.flatnonzero(~trace['excluded'])
            witness = item['witness']
            index = witness['index'] if witness else keep[0] if len(keep) else None
            shift = item['witness_mm'] if witness else item['nearest_grid_not_excluded_mm']
            if ((index is None) != (shift is None) or len(keep) != item['not_excluded']
                    or (shift and (index not in keep or not same(wd[index]*1000, shift)))):
                raise ValueError('Offset sample mismatch')
            records[(pose, int(yaw), label)] = dict(
                name=name, target=target['translation'], centerTool=tools[0].tolist(),
                shift=shift, delta=millimetres(axes[:, :2] @ wd[index]) if shift else None,
                shiftedTool=tools[index].tolist() if shift else None,
                retained=item['retained_by_radius_mm'], ik=item['sampled_ik'],
                gap=millimetres(trace['gap_m'][index]) if shift else None)
    return records


def candidate(row, request, wdh, offsets):
    pose, yaw = row['pose'], row['yaw_deg']
    center = np.asarray(row['center_container'])
    extent = np.array([wdh['WDH'.index(a)] for a in pose])
    bottom = center[2] - extent[2]/2
    proof = row['support']
    if (identity(row) != row['key'] or row['grid'] != request['grid']
            or row['source'] != CONTENT or row['scene'] != SCENE or row['model'] != MODEL
            or row['case_id'] != request['case_id'] or tuple(row['wdh']) != wdh
            or (pose, yaw) not in DIRECTIONS or not same(row['extent'], extent)
            or not same(row['bottom_z_container'], bottom)
            or not same(row['inward_m'], center[0]-ORIGIN[0]/1000)
            or row['tcp_from_box'] != dict(translation=[0, 0, wdh[2]/2], quaternion_xyzw=[1, 0, 0, 0])
            or proof['source_digest'] != CONTENT or not same(proof['requested_bottom_z_container'], bottom)
            or proof['verdict'] != 'missing' or proof['guaranteed_m2']
            or proof['execution_permit'] or row['execution_permit']):
        raise ValueError('Unbound field candidate')
    direction = (request['pose_id'], request['yaw_deg'])
    if direction == AUTO and pose not in ('WDH', 'DWH'):
        raise ValueError('Automatic request must be upright')
    if direction != AUTO and direction != (pose, yaw):
        raise ValueError('Candidate direction mismatch')
    offset = None
    if direction != AUTO and row['case_id'] == 'carryon':
        for label in row['labels']:
            item = offsets.pop((pose, yaw, label), None)
            if item:
                if (offset or not same(center, item['target'])
                        or not same(row['tool_xyz_world'], item['centerTool'])):
                    raise ValueError('Offset position mismatch')
                offset = item
    return dict(id=row['candidate_id'], key=row['key'], labels=row['labels'], pose=pose, yaw=yaw,
                base=millimetres(center - extent/2 - ORIGIN/1000), extent=millimetres(extent),
                entry=row['entry'], inward=millimetres(row['inward_m']), bottom=millimetres(bottom),
                gap=millimetres(row['nominal_gap_m']), first=row['first'], body=row['body']['status'],
                release=row['release']['status'], areas=row['window']['areas_m2'],
                layers=len(row['window']['layers']), missing=proof['missing'], offset=offset)


def field_requests(field, offsets):
    if (field['model'] != MODEL or field['source'] != CONTENT or field['scene'] != SCENE
            or field['checkpoint'] != CHECKPOINT or field['execution_permit']):
        raise ValueError('Stale field source')
    boxes = sizes()
    expected = [(name, pose, yaw) for name in boxes for pose, yaw in (*DIRECTIONS, AUTO)]
    if [(r['case_id'], r['pose_id'], r['yaw_deg']) for r in field['requests']] != expected:
        raise ValueError('Incomplete directions')
    result = []
    for r in field['requests']:
        name, pose, yaw = r['case_id'], r['pose_id'], r['yaw_deg']
        if (r['grid'] != f'{name}/{pose}-{yaw}.csv.gz' or not r['candidates']
                or r['execution_permit'] or r['status'] != 'no_admitted_candidate'):
            raise ValueError('Invalid review request')
        rows = [candidate(c, r, boxes[name], offsets) for c in r['candidates']]
        rows.sort(key=lambda c: ('entry' not in c['labels'], 'entrance_review' not in c['labels']))
        result.append(dict(grid=r['grid'], pose=pose, yaw=yaw, windows=r['windows'], rows=rows))
    if offsets:
        raise ValueError('Unmatched offsets')
    return result


def controlled(report):
    positive, guard = report['positive'], report['controls']['guard']
    proof = positive['support']
    scenario = proof['scenarios'][proof['worst_scenario']]
    if (not same(positive['target']['quaternion_xyzw'], PlacementRotation(math.pi/2).quaternion())
            or guard['guaranteed_m2'] != proof['guaranteed_m2']
            or proof['source_digest'] != positive['source'] or proof['verdict'] != 'proved'
            or guard['source'] == positive['source'] or guard['axes']['support'] != 'missing'
            or guard['xyz'] != [40, 24, 12] or guard['execution_permit'] or positive['execution_permit']):
        raise ValueError('Invalid two-box comparison')
    rects = []
    for kind, cells in {**scenario['contact_xy_container'], 'seam': scenario['holes_xy_container']}.items():
        for cell in cells:
            x, y, u, v = millimetres(cell)
            if u > x and v > y:
                rects.append([x, y, u, v, kind])
    center = np.asarray(positive['target']['translation'])
    extent = np.asarray(sizes()['carryon'])[[1, 0, 2]]
    return dict(pose='DWH', yaw=90, base=millimetres(center-extent/2), extent=millimetres(extent),
                bottom=millimetres(proof['bottom_z_container']), rects=rects,
                sources=[positive['source'], guard['source']], route=positive['route'],
                guardXY=millimetres(np.array(guard['xyz'][:2])*.02-.6),
                guaranteed=proof['guaranteed_m2']*1e6, seam=millimetres(scenario['seam_m']))


def export(survey, diagnostics, offsets, reference, target, *, field_path=None):
    data = bundle(survey)
    field = read(field_path or diagnostics/'entry.json')
    scene = Path(read(survey/'source.json')['path'])/'scene.yaml'
    if sha256(scene.read_bytes()).hexdigest() != SCENE:
        raise ValueError('Changed survey scene')
    world = Rotation.from_quat(field['world_from_container']['quaternion_xyzw']).as_matrix()
    requests = field_requests(field, offset_records(offsets, read(reference), world))
    for i, case in enumerate(data['cases']):
        del case['poses'], case['auto']
        case['requests'] = requests[i*9:(i+1)*9]
    data.update(control=controlled(read(diagnostics/'raised.json')), source=CONTENT, model=MODEL, scene=SCENE)
    html = (HERE/'entry.html').read_text()
    for file in ('entry.css', 'entry_cells.js', 'scene.js', 'entry_scene.js', 'entry.js'):
        html = html.replace('/*'+file+'*/', (HERE/file).read_text())
    payload = json.dumps(data, allow_nan=False, separators=(',', ':')).replace('<', r'\u003c')
    target.write_text(html.replace('/*DATA*/', payload), encoding='utf-8')
    return data


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ('survey', 'diagnostics', 'offsets', 'reference', 'target'):
        cli.add_argument(name, type=Path)
    cli.add_argument('--field-path', type=Path, help='Override the E3B field report only')
    export(**vars(cli.parse_args()))
