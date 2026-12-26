"""Summarize sealed requests without changing the solver, clocks or archived verdicts."""
from collections import Counter
from pathlib import Path
import csv
import json
import sys

from g10_planes.integration.support.workload import AUTO, DIRECTIONS, sizes


def read(path):
    return json.loads(path.read_bytes())


def outcome(row, attempts):
    """A timeout on an earlier branch cannot undo a later verified success."""
    if row['complete']:
        if not row['planned'] or row['release_count'] != 1:
            raise ValueError('INCOMPLETE_RELEASE')
        return 'complete', ()
    if row['planned']:
        return row['reason'], ()
    if row['release_count']:
        raise ValueError('UNPLANNED_RELEASE')
    if row['reason'] != 'CANDIDATES_EXHAUSTED':
        return row['reason'], ()
    expired = set()
    local = []
    for step in attempts:
        if step['motion'] == 'not_evaluated':
            continue
        local.append(step['local'])
        if 'DEADLINE' in step['local']:
            expired.add('local')
        for result in step['outcomes']:
            if 'DEADLINE' in result.get('reason', ''):
                expired.add('certification')
            if any('DEADLINE' in edge['reason'] for edge in result.get('edges', ())):
                expired.add('connection')
    if expired:
        return 'native_deadline', tuple(sorted(expired))
    if local and set(local) == {'NO_LOCAL_BRANCH'}:
        return 'no_local_branch_in_shortlist', ()
    if not local:
        return 'no_admitted_candidate', ()
    return 'no_certified_route_in_shortlist', ()


def controlled(root):
    for i, name in enumerate(('direct','single','cross','shift','turn','fresh','side')):
        base = root/f'world{i}'/'native'
        rows = [json.loads(line) for line in (base/'results.jsonl').read_text().splitlines()]
        if [(r['pose'],r['yaw']) for r in rows] != [*DIRECTIONS, AUTO]:
            raise ValueError('INCOMPLETE_DIRECTION_MATRIX')
        for row in rows:
            folder = base/row['label']
            if row['scenario'] != name or read(folder/'outcome.json') != row:
                raise ValueError('WRONG_TRIAL')
            if row['planned'] and read(folder/'audit.json')['route'] != read(folder/'path.json')['digest']:
                raise ValueError('WRONG_ROUTE')
            reason, stages = outcome(row, read(folder/'attempts.json'))
            yield dict(world=name, box=row['name'], pose=row['pose'], yaw=row['yaw'],
                       result=reason, deadlines='|'.join(stages), raw=row['reason'],
                       planned=row['planned'], complete=row['complete'], scans=row['scans'],
                       releases=row['release_count'], evidence=str(folder.relative_to(root)))


def field(root):
    grid = root/'survey'
    source = read(grid/'source.json')['source']
    for name, wdh in sizes().items():
        path = grid/name/'requests.jsonl'
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        if [(r['pose_id'],r['yaw_deg']) for r in rows] != [*DIRECTIONS, AUTO]:
            raise ValueError('INCOMPLETE_FIELD_MATRIX')
        for row in rows:
            if (row['source'] != source['content_sha256'] or row['case_id'] != name
                    or tuple(row['wdh']) != wdh or source['map_revision'] != 1948):
                raise ValueError('WRONG_FIELD_INPUT')
            if row['targets']:
                raise ValueError('FIELD_PATH_REVIEW_REQUIRED')
            yield dict(world='R1948', box=name, pose=row['pose_id'], yaw=row['yaw_deg'],
                       result='no_admitted_candidate', deadlines='', raw=row['diagnostics']['reason'],
                       planned=False, complete=False, scans=0, releases=0,
                       evidence=str(path.relative_to(root)))


if __name__ == '__main__':
    root = Path(sys.argv[1])
    rows = [*controlled(root), *field(root)]
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
    print(Counter(r['result'] for r in rows), file=sys.stderr)
