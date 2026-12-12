"""Account for every fixed workload key including early task refusals."""
from collections import Counter
from itertools import product


def workload(seeds):
    rows = [dict(case=case, order=order, seed=seed)
            for case, order, seed in product(('F0','F1','F2','F3'), ('A','B'), seeds)]
    if not rows or len(set(map(key, rows))) != len(rows):
        raise ValueError('EMPTY_OR_DUPLICATE_WORKLOAD')
    return rows


def key(row):
    return row['case'], row['order'], row['seed']


def index(rows, jobs):
    actual = {}
    for row in rows:
        identity = key(row)
        if identity in actual:
            raise ValueError('DUPLICATE_RESULT')
        if 'error' not in row:
            actions = row['actions']
            views = row['observations']
            if (len(views) != len(actions)+1 or len(actions) > 3 or
                    any(v['generation'] != i for i, v in enumerate(views)) or
                    any(a['stamp_ns'] >= b['stamp_ns'] for a, b in zip(views, views[1:]))):
                raise ValueError('MISSING_OBSERVATION')
            if row['terminal'] == 'COMPLETE' and row['stable'] != 3:
                raise ValueError('FALSE_COMPLETION')
            if not row['terminal'] or not row['snapshot']['sha256']:
                raise ValueError('MISSING_TERMINAL')
        actual[identity] = row
    if set(actual) != set(map(key, jobs)):
        raise ValueError('UNPAIRED_RESULTS')
    return actual


def compare(baseline, variant, jobs):
    rows = []
    for job in jobs:
        a, b = baseline[key(job)], variant[key(job)]
        if 'error' in a or 'error' in b:
            rows.append(dict(**job, classification='infrastructure', baseline=a, variant=b))
            continue
        first = None
        for i, (left, right) in enumerate(zip(a['observations'], b['observations'])):
            if left != right:
                raise ValueError('MAP_CHANGED_BEFORE_ACTION:' + str(key(job)))
            if i < len(a['actions']) and i < len(b['actions']):
                x, y = a['actions'][i], b['actions'][i]
                if x['displacement'] != y['displacement']:
                    raise ValueError('UNPAIRED_DISTURBANCE')
                if x['id'] != y['id']:
                    first = i
                    break
        if first is None and (a['terminal'] != b['terminal'] or len(a['actions']) != len(b['actions'])):
            raise ValueError('UNEXPLAINED_TERMINAL')
        delta = b['volume_m3'] - a['volume_m3']
        rows.append(dict(**job, classification='win' if delta > 0 else 'loss' if delta < 0 else 'tie',
                         volume_delta_m3=delta, first_different_action=first, baseline=a, variant=b))
    counts = Counter(row['classification'] for row in rows)
    complete = {name: sum(row[name].get('terminal') == 'COMPLETE' for row in rows)
                for name in ('baseline', 'variant')}
    return dict(total=len(rows), counts=counts, complete=complete, pairs=rows)
