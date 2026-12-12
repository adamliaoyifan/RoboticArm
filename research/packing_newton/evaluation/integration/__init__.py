"""Reconcile raw world traces with decisions before interpreting paired outcomes."""
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path

from ..pairs import compare, index, workload


def read(path):
    return json.loads(path.read_bytes())


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def verify_order(record, model):
    native = [item['position_id'] for item in record['window']['positions']]
    authorized = {v['id'] for v in record['admission'] if v['accepted']}
    require(len(native) == len(authorized) and set(native) == authorized, 'INVALID_ADMITTED_SET')
    inferred = record['decision']
    if not model or model['position_ranker'] == 'native' or not native:
        require(inferred is None and record['order'] == native, 'UNEXPECTED_INFERENCE')
        return
    mode = model['position_ranker']
    require(inferred['position_ranker'] == mode and inferred['window_sha256'] == record['window_sha256'],
            'WRONG_DECISION')
    require(all(inferred['receipt'][key] == model[key] for key in ('weights_sha256', 'manifest_sha256')),
            'WORKER_RECEIPT_MISMATCH')
    eligible = native[:4] if mode == 'hybrid' else native
    scores = inferred['scores']
    require(set(scores) == set(eligible) and all(type(x) in (float, int) and math.isfinite(x)
                                                for x in scores.values()), 'INVALID_MODEL_SCORES')
    expected = sorted(eligible, key=lambda k: (-scores[k], k)) + native[len(eligible):]
    require(inferred['policy_order'] == record['order'] == expected, 'INCORRECT_ORDER')


def audit_world(row, model, counts):
    folder = Path(row['folder'])
    require('error' not in row, 'INCOMPLETE_WORLD')
    actions = row['actions']
    for index, view in enumerate(row['observations']):
        step = folder / str(index)
        obs = read(step/'observation.json')
        source = Path(obs['source'])
        require(view == obs['view'], 'WRONG_OBSERVATION')
        require(sha256((source/'returns.npz').read_bytes()).hexdigest() == view['scan_sha256'],
                'WRONG_SENSOR_INPUT')
        if step != source:
            counts['shared_observation_references'] += 1
        if not obs['window']:
            require(index == len(actions) == 3 and not obs['order'], 'MISSING_WINDOW')
            continue
        record = read(source/'decision.json')
        observation = record['window']['observation']
        require(observation['snapshot_id'] == view['map_sha256'] and
                observation['observation_id'] == view['scan_sha256'] and
                observation['generation'] == index and record['order'] == obs['order'], 'MAP_MISMATCH')
        verify_order(record, model)
        counts['windows'] += 1
        counts['receipts'] += int(record['decision'] is not None)
        if index == len(actions):
            require(not obs['order'] or row['terminal'] != 'NO_POSITION', 'UNEXPLAINED_STOP')
            continue
        chosen = actions[index]
        require(obs['order'] and obs['order'][0] == chosen['id'], 'DISPATCH_MISMATCH')
        selected = next(r for r in record['window']['positions'] if r['position_id'] == chosen['id'])
        action = read(step/'action.json')
        require(selected['key'][0] == action['target']['center_container'], 'TARGET_CHANGED')
        physics = read(step/'physics.json')
        require(physics['outcome'] == chosen['outcome'] and
                sha256((step/'trace.npz').read_bytes()).hexdigest() == physics['trace']['sha256'],
                'PHYSICS_RECEIPT_MISMATCH')
        counts['releases'] += 1
    final = read(folder/str(len(actions))/'snapshot.json')
    computed = sha256(json.dumps(final, sort_keys=True, allow_nan=False).encode()).hexdigest()
    require(computed == row['snapshot']['sha256'] and final['actions'] == actions, 'SNAPSHOT_MISMATCH')
    counts['worlds'] += 1


def audit(folder):
    manifest = read(folder/'manifest.json')
    jobs = manifest['jobs']
    seeds = sorted({r['seed'] for r in jobs})
    require(jobs == workload(seeds), 'WRONG_WORKLOAD')
    report = dict(revision=manifest['revision'], seeds=seeds, full_q=seeds == list(range(32)))
    tables = {}
    for policy in ('legacy', 'priority', 'candidate'):
        counts = Counter()
        rows = [json.loads(line) for path in folder.glob(policy+'-*/results.jsonl')
                for line in path.read_text().splitlines()]
        tables[policy] = index(rows, jobs)
        for row in rows:
            audit_world(row, manifest['model'] if policy == 'candidate' else None, counts)
            counts['complete'] += int(row['terminal'] == 'COMPLETE')
        report[policy] = dict(counts)
    for policy in ('priority', 'candidate'):
        result = compare(tables['legacy'], tables[policy], jobs)
        require(result == read(folder/(policy+'.json')), 'PAIR_REPORT_MISMATCH')
        report[policy]['divergent'] = sum(row['first_different_action'] is not None for row in result['pairs'])
    report['isolated_observations'] = all(not report[p].get('shared_observation_references')
                                          for p in ('legacy', 'priority', 'candidate'))
    return report
