#!/usr/bin/env python3
"""Freeze an explicit diagnostic floor domain before any new full sweep.

Coordinates come from the archived native grid and captured settled targets.
No rounded half-grid keys replace original continuous coordinates. This is a
finite sampling domain, not a claim of continuous geometric completeness.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[6]/'src/luggage_planning'))
from luggage_planning.joint_operation.admission_audit import binding_identity
from luggage_planning.joint_operation.admission_replay import canonical, digest, read_object

p = argparse.ArgumentParser()
p.add_argument('--store', type=Path, required=True)
p.add_argument('--snapshot', required=True)
p.add_argument('--out', type=Path, required=True)
p.add_argument('--grid-only', action='store_true',
               help='Freeze the native/half-offset grid without the much larger local Cartesian domain')
a = p.parse_args()
a.out.mkdir(parents=True, exist_ok=False)
snapshot = read_object(a.store, a.snapshot)
rows = [json.loads(line) for line in (a.store/'branches.jsonl').read_text().splitlines()]
groups, records, xyz, origins = {}, [], set(), {}
for row in rows:
    record = read_object(a.store, row['replay_sha256'])
    if record['snapshot_sha256'] != a.snapshot:
        raise ValueError('MIXED_SNAPSHOT')
    records.append((row['replay_sha256'], record))
    key = binding_identity(record)
    groups.setdefault(key, row['replay_sha256'])
    xyz.add(tuple(record['inputs']['settled_box_pose_container']['translation']))

volume = snapshot['volume']
resolution = volume['resolution']
ox, oy = volume['origin_xy']
points = {}

def add(x, y, family):
    # Exact numeric identity only: no snapping, rounding or inferred tolerance.
    key = (float(x), float(y))
    points.setdefault(key, set()).add(family)

for phase, nx, ny in ((.5, volume['nx'], volume['ny']),
                      (1., volume['nx']-1, volume['ny']-1)):
    for ix in range(nx):
        for iy in range(ny):
            add(ox+(ix+phase)*resolution, oy+(iy+phase)*resolution,
                'native_centres' if phase == .5 else 'half_offset')
for x, y, z in ([] if a.grid_only else sorted(xyz)):
    add(x, y, 'archived_exact')
    for distance in (resolution/2, resolution, 2*resolution):
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx or dy:
                    add(x+dx*distance, y+dy*distance, 'archived_local_exact')

domain = dict(schema='measured_admission_domain_v1', snapshot_sha256=a.snapshot,
    binding_records=list(groups.values()), points_xy=[list(key) for key in sorted(points)],
    scope='floor-supported settled centres only; exact archived directed orientations',
    point_families='native_centres + half_offset' if a.grid_only else 'native + archive + local',
    generator_sha256=__import__('hashlib').sha256(Path(__file__).read_bytes()).hexdigest())
(a.out/'domain.json').write_bytes(canonical(domain)+b'\n')
with (a.out/'point_keys.jsonl').open('w') as stream:
    for index, ((x, y), families) in enumerate(sorted(points.items())):
        stream.write(json.dumps(dict(index=index, x=x.hex(), y=y.hex(), families=sorted(families)))+'\n')
with (a.out/'record_bindings.jsonl').open('w') as stream:
    for sha, record in records:
        stream.write(json.dumps(dict(replay_sha256=sha, sequence=record['sequence'],
            candidate_id=record['candidate_id'], branch_id=record['branch_id'],
            binding_identity=binding_identity(record),
            target=record['inputs']['settled_box_pose_container'], expected=record['expected']))+'\n')
summary = dict(domain_sha256=digest(domain), branch_rows=len(rows),
    full_binding_groups=len(groups), archived_exact_xyz=len(xyz),
    exact_points=len(points), expected_pairs=len(points)*len(groups),
    family_memberships=dict(Counter(f for families in points.values() for f in families)),
    source_snapshot=a.snapshot, continuous_space_completeness=False)
(a.out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
print(json.dumps(summary, sort_keys=True))
