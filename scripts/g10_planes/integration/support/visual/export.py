"""Export the archived R1948 maximum-contact refusals. No ROS or server required."""
import argparse
from base64 import b64encode
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from g10_planes.integration.support.workload import AUTO, CASES_SHA256, DIRECTIONS, sizes

HERE = Path(__file__).resolve().parent
NATIVE_SHA256 = '1406d45df1ca0de63aece65302edc75a2abf20b472427fdc0ad17193be9f624a'
CHECKPOINT = '9ab8035ab74c6271e593d4842b56645c04dd5744cf943d809d7991a7711bad69'
CONTENT = '1bd44cbdd2697aed57ad5c53554f0633199697236b55eb2300e426b1b2de24cf'
# R1948 container_link in millimetres. The last active voxel ends at the ceiling.
ORIGIN = np.array([-745, -985, 530])
PITCH = 10
CEILING = 2117


def load_grid(raw):
    if sha256(raw).hexdigest() != NATIVE_SHA256:
        raise ValueError('R1948_NATIVE_DIGEST_MISMATCH')
    volume = np.frombuffer(raw, np.uint8).reshape(159, 197, 149)
    hit = volume == 2
    occupied = hit.any(axis=0)
    unknown = ~occupied & ((volume == 0).any(axis=0) | (volume == 3).all(axis=0))
    tops = np.where(occupied, len(volume)-hit[::-1].argmax(axis=0), 0)
    heights = np.where(unknown, 255, tops).astype('u1')
    voxels = np.stack(np.nonzero(hit)[::-1], axis=1).astype('u1')
    return heights, voxels


def inspect(row, heights, size):
    direction = row['pose_id']
    best = row['diagnostics']['best_rejected']
    if row['targets'] or best['reason'] != 'unknown_above_floor':
        raise ValueError('NOT_A_COLUMN_REFUSAL')
    yaw = round(np.degrees(best['heading_rad'])) % 360
    if direction == 'auto':
        direction = 'DWH' if yaw % 180 else 'WDH'
    elif yaw != row['yaw_deg']:
        raise ValueError('CHANGED_YAW')
    axes = dict(zip('WDH', size))
    extent = np.array([axes[a] for a in direction])
    center = np.array(best['center_container'])*1000
    base = np.round(center-extent/2-ORIGIN, 6)
    x, y, z = base
    w, d, h = extent
    if min(base) < 0 or x+w > 1490 or y+d > 1970:
        raise ValueError('FOOTPRINT_OUTSIDE_GRID')

    def overlap(low, width, n):
        left = np.arange(n)*PITCH
        return np.maximum(0, np.minimum(left+PITCH, low+width)-np.maximum(left, low))

    area = np.outer(overlap(y,d,197), overlap(x,w,149))
    missing = heights == 255
    top_mm = np.minimum(heights.astype(int)*PITCH, CEILING-ORIGIN[2])
    signed = ~missing & (top_mm == z)
    if np.any((area > 0) & ~missing & (top_mm > z)):
        raise ValueError('PENETRATION_IN_INPUT')
    contact = area[signed].sum()
    unknown = area[missing].sum()
    support = best['support']
    if (abs(contact/1e6-support['supported_area_m2']) > 1e-9
            or abs(w*d/1e6-support['footprint_area_m2']) > 1e-9
            or abs(contact/(w*d)-support['support_ratio']) > 1e-9
            or np.count_nonzero(missing & (area > 0)) != support['unknown_columns']
            or support['min_support_ratio'] != .6):
        raise ValueError('ARCHIVED_CONTACT_MISMATCH')
    return dict(pose=direction, base=base.tolist(), extent=extent.tolist(),
                contact=contact, unknown=unknown, lower=w*d-contact-unknown)


def bundle(folder):
    meta = json.loads((folder/'source.json').read_bytes())
    if (meta['source']['map_revision'] != 1948 or meta['cases'] != CASES_SHA256
            or meta['checkpoint'] != CHECKPOINT or meta['source']['content_sha256'] != CONTENT):
        raise ValueError('R1948_METADATA_MISMATCH')
    heights, voxels = load_grid((folder/'native.bin').read_bytes())
    cases = []
    for name, wdh in sizes().items():
        size = [round(x*1000) for x in wdh]
        rows = [json.loads(line) for line in (folder/name/'requests.jsonl').read_text().splitlines()]
        if {(r['pose_id'],r['yaw_deg']) for r in rows} != {*DIRECTIONS, AUTO} or len(rows) != 9:
            raise ValueError('INCOMPLETE_REQUEST_SET')
        poses = {}
        for row in rows:
            if row['case_id'] != name or tuple(row['wdh']) != wdh or row['source'] != CONTENT:
                raise ValueError('REQUEST_SOURCE_MISMATCH')
            result = inspect(row, heights, size)
            if row['pose_id'] == 'auto':
                auto = result
            elif poses.setdefault(result['pose'], result) != result:
                raise ValueError('OPPOSITE_YAW_RESULT_CHANGED')
        if auto != poses[auto['pose']]:
            raise ValueError('AUTO_RESULT_CHANGED')
        cases.append(dict(name=name, size=size, poses=poses, auto=auto['pose']))
    return dict(cases=cases, origin=ORIGIN.tolist(), pitch=PITCH, ceiling=CEILING,
                voxels=b64encode(voxels.tobytes()).decode(), tops=b64encode(heights.tobytes()).decode())


def export(folder, target):
    data = bundle(folder)
    html = (HERE/'viewer.html').read_text()
    for slot, value in [('STYLE', (HERE/'style.css').read_text()),
                        ('DATA', json.dumps(data, allow_nan=False, separators=(',',':'))),
                        ('SCENE', (HERE/'archive.js').read_text()+(HERE/'scene.js').read_text()), ('UI', (HERE/'viewer.js').read_text())]:
        html = html.replace('/*'+slot+'*/', value)
    target.write_text(html, encoding='utf-8')
    print(f"{len(data['cases'])} boxes, 135 requests, 60 pose results, {len(html)} chars")


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('survey', type=Path)
    cli.add_argument('output', type=Path)
    args = cli.parse_args()
    export(args.survey, args.output)
