"""Summarize exact-input repeat effects without decoding or rerunning IK."""
from collections import Counter, defaultdict
import hashlib
import itertools
import json
import math
from pathlib import Path

root = Path(__file__).resolve().parent
source = root / 'ik_inputs.json'
record = json.loads(source.read_text())
groups = defaultdict(list)
for row in record['rows']:
    groups[(row['phase'], row['effective_identity'])].append(row)
positive_differences = []
for (phase, identity), rows in groups.items():
    if phase != 'plane' or len(rows) != 2 or not all(row['success'] for row in rows):
        continue
    delta = [b-a for a,b in zip(rows[0]['returned_joints'], rows[1]['returned_joints'])]
    wrapped = [(value+math.pi) % math.tau-math.pi for value in delta]
    positive_differences.append(dict(identity=identity,
        request_files=[row['request_file'] for row in rows],
        response_files=[row['response_file'] for row in rows],
        raw_joint_delta=delta, raw_max_abs_rad=max(map(abs, delta)),
        wrapped_max_abs_rad=max(map(abs, wrapped))))
target_groups = defaultdict(list)
for row in record['rows']:
    if row['phase'] == 'outside':
        target_groups[row['target_scene_identity']].append(row)
outside = []
for identity, rows in target_groups.items():
    pairs = list(itertools.combinations(rows, 2))
    outside.append(dict(target_scene_identity=identity, calls=len(rows),
        exact_seed_count=len({tuple(row['fields']['seed_joints']) for row in rows}),
        max_raw_seed_separation_rad=max(max(abs(b-a) for a,b in
            zip(left['fields']['seed_joints'], right['fields']['seed_joints'])) for left,right in pairs),
        max_wrapped_seed_separation_rad=max(max(abs((b-a+math.pi) % math.tau-math.pi) for a,b in
            zip(left['fields']['seed_joints'], right['fields']['seed_joints'])) for left,right in pairs)))
repeat_relationships = {}
for phase in ('plane', 'outside', 'inside'):
    selected = [rows for (kind,_),rows in groups.items() if kind == phase and len(rows)>1]
    repeat_relationships[phase] = dict(
        group_count=len(selected), same_candidate=all(len({row['candidate_id'] for row in rows})==1 for rows in selected),
        two_different_carry_branches=all(len({row['carry_id'] for row in rows})==2 for rows in selected),
        seed_origin_pairs=dict(Counter(' / '.join(row['seed_name'].split(':')[0] for row in rows) for rows in selected)))
result = dict(scope='Differences are observations, no tolerance-based merge or native replay',
    successful_identical_plane_pairs=len(positive_differences),
    changed_returned_joints=sum(row['raw_max_abs_rad']>0 for row in positive_differences),
    raw_delta_above_1e_6_rad=sum(row['raw_max_abs_rad']>1e-6 for row in positive_differences),
    raw_delta_above_0_01_rad=sum(row['raw_max_abs_rad']>.01 for row in positive_differences),
    largest_positive_differences=sorted(positive_differences, key=lambda row: row['raw_max_abs_rad'], reverse=True),
    outside_target_groups=outside, repeat_relationships=repeat_relationships,
    inputs={str(source):hashlib.sha256(source.read_bytes()).hexdigest(),
            str(Path(__file__).resolve()):hashlib.sha256(Path(__file__).read_bytes()).hexdigest()})
output = root / 'effects.json'
with output.open('x') as stream:
    json.dump(result, stream, sort_keys=True, indent=2)
    stream.write('\n')
print(json.dumps({key:value for key,value in result.items()
                  if key not in ('largest_positive_differences', 'outside_target_groups', 'inputs')}, indent=2))
