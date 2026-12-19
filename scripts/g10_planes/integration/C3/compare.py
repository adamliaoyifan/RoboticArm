import argparse
from collections import Counter
import csv
import gzip
from hashlib import sha256
from itertools import zip_longest
import json
from pathlib import Path
import re
from zipfile import BadZipFile
import zlib

import numpy as np


REFERENCE = '6d4947eb15b0d53024ee8e4c04ce16bee83ad8bf'
INPUTS = Path(__file__).resolve().parents[2] / 'r1948.sha256'
FOOTPRINTS = {
    'P3-A': (0, 6), 'P3-B': (0, 42),
    'P1-A': (552, 316), 'P1-B': (690, 544),
    'paired26-A': (0, 6), 'paired26-B': (0, 42),
    'stress47-A': (109, 50), 'stress47-B': (227, 162),
}
ORIGINAL = ('P3', 'P1')
FLOAT_FIELDS = ('coverage', 'measured', 'margin_m', 'contact', 'contact_margin_m')
FIELDS = ('id', 'angle', 'x', 'y', 'coverage', 'measured', 'margin_m', 'contact',
          'contact_margin_m', 'production_accepted', 'production_reason', 'nominal_block',
          'penetration_columns', 'release_block', 'approach_block', 'reason')


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def read_run(run):
    revision = (run / 'revision').read_text().strip()
    require(re.fullmatch('[0-9a-f]{40}', revision), f'{run} invalid revision')
    require(not (run / 'git-status.txt').read_text().strip(), f'{run} dirty checkout')
    require((run / 'exit').read_text().strip() == '0', f'{run} replay failed')
    require((run / 'inputs.sha256').read_bytes() == INPUTS.read_bytes(), f'{run} input manifest')
    for line in INPUTS.read_text().splitlines():
        digest, name = line.split()
        require(sha256((run / name).read_bytes()).hexdigest() == digest, f'{run} {name} digest')
    root = run / 'candidate'
    summary = json.loads((root / 'summary.json').read_text())
    require(summary.keys() == FOOTPRINTS.keys(), f'{run} incomplete summary')
    with (root / 'comparison.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    require(Counter(r['case'] for r in rows) == Counter(FOOTPRINTS.keys()), f'{run} F06A groups')
    return revision, summary, {row['case']: row for row in rows}


def compare_masks(left, right, plane):
    name = plane + '-masks.npz'
    with np.load(left / name) as first, np.load(right / name) as second:
        for field in ('band', 'holes', 'conflicts', 'tops'):
            require(np.array_equal(first[field], second[field], equal_nan=True), f'{name} {field}')


def compare_trace(left, right, key, ranked, reasons):
    name = key + '-windows.csv.gz'
    remaining = {p['id']: p for p in ranked}
    require(len(remaining) == len(ranked), f'{key} duplicate ranked window')
    counts = Counter()
    accepted = total = 0
    with gzip.open(left / name, 'rt') as a, gzip.open(right / name, 'rt') as b:
        ref, actual = csv.reader(a), csv.reader(b)
        require(next(ref, []) == next(actual, []) == list(FIELDS), f'{key} trace header')
        for total, (first, row) in enumerate(zip_longest(ref, actual), 1):
            require(first and row and len(first) == len(row) == len(FIELDS),
                    f'{key} incomplete trace row {total}')
            if first != row:
                for field, old, new in zip(FIELDS, first, row):
                    if field in FLOAT_FIELDS and old and new:
                        old, new = float(old), float(new)
                    require(old == new, f'{key} {first[0]} {field} {old!r} != {new!r}')
            identity, angle, x, y = row[:4]
            reason = row[-1]
            counts[angle + '/' + (reason or 'passed')] += 1
            if reason:
                continue
            require(identity in remaining, f'{key} unranked window {identity}')
            item = remaining.pop(identity)
            window = item['window']
            require((int(angle), int(x), int(y)) == (window['angle'], window['x'], window['y']),
                    f'{key} {identity} trace footprint')
            trace = dict(zip(FIELDS, row))
            production_reason = item['production_reason']
            require(trace['production_reason'] == (production_reason or '')
                    and trace['production_accepted'] == str(production_reason is None),
                    f'{key} {identity} production verdict')
            accepted += production_reason is None
    require(total == {'A': 32244, 'B': 34128}[key[-1]], f'{key} trace count {total}')
    require(not remaining and counts == reasons, f'{key} trace reasons or missing windows')
    return accepted


def compare_group(left, right, key, summaries, comparison):
    name = key + '-rank.json'
    ref, actual = (json.loads((folder / name).read_text()) for folder in (left, right))
    expected = ref.pop('ranked')
    ranked = actual.pop('ranked')
    plane = key.split('-')[0]
    footprints = FOOTPRINTS[key]
    counts = dict(zip(('0', '90', '180', '270'), footprints * 2))
    require(len(ranked) == len(expected) == sum(footprints), f'{key} window count')
    for index, (first, item) in enumerate(zip(expected, ranked)):
        if first != item:
            fields = [k for k in sorted(first.keys() | item.keys())
                      if k not in item or k not in first or first[k] != item[k]]
            raise ValueError(f'{key} rank {index} {first["id"]} differs in {fields}')
        window = item['window']
        angle = window['angle']
        require(angle in (0, 90) and item['headings_deg'] == [angle, angle + 180],
                f'{key} {item["id"]} headings')
        require(window['width'] > 0 and window['depth'] > 0 and len(window['center']) == 3,
                f'{key} {item["id"]} footprint')
    require(Counter(str(h) for p in ranked for h in p['headings_deg']) == Counter(counts), f'{key} headings')
    require(ref == actual, f'{key} rank metadata or shortlist')
    for summary in summaries:
        data = {k: v for k, v in summary[key].items() if k not in ('seconds', 'rss_kib')}
        require(data == actual, f'{key} summary disagrees with rank')
    require(actual['case'] == key and actual['counts'] == counts, f'{key} case or heading counts')
    require(int(comparison['unique']) == len(ranked) and all(int(comparison[h]) == n for h, n in counts.items()),
            f'{key} F06A counts')
    selection = actual['selection']
    source = selection['source']['content_sha256']
    require((source == actual['collision_map']) == (plane in ORIGINAL), f'{key} collision identity')
    require(actual['shortlist'][0] == ranked[0]['id'], f'{key} recommendation')
    accepted = compare_trace(left, right, key, ranked, actual['reasons'])
    require(plane not in ORIGINAL or accepted == 0, f'{key} production accepted {accepted}')
    return dict(windows=len(ranked), headings=counts, recommendation=ranked[0]['id'],
                directed=sum(counts.values()), production_accepted=2 * accepted, source=source,
                collision_map=actual['collision_map'], mask_sha256=selection['mask_sha256'])


def compare(reference, candidate):
    base, original, expected = read_run(reference)
    head, current, comparison = read_run(candidate)
    require(base == REFERENCE and head != base, 'reference or candidate revision')
    require(expected == comparison, 'F06A comparison.csv')
    left, right = reference / 'candidate', candidate / 'candidate'
    for name in ('native.bin', 'columns.csv', 'paired26-delta.csv', 'stress47-delta.csv'):
        require((left / name).read_bytes() == (right / name).read_bytes(), f'{name} mismatch')
    groups = {}
    for key in FOOTPRINTS:
        if key.endswith('-A'):
            compare_masks(left, right, key.split('-')[0])
        groups[key] = compare_group(left, right, key, (original, current), comparison[key])
    upright = [group for key, group in groups.items() if key.startswith(ORIGINAL)]
    return dict(verdict='pass', reason='', reference=base, candidate=head, groups=groups,
                upright_records=sum(g['directed'] for g in upright),
                production_accepted=sum(g['production_accepted'] for g in upright))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('reference_run', type=Path)
    parser.add_argument('candidate_run', type=Path)
    parser.add_argument('outfile', type=Path)
    args = parser.parse_args()
    try:
        report = compare(args.reference_run, args.candidate_run)
    except FileNotFoundError as error:
        report = dict(verdict='not_evaluated', reason=str(error))
    except (ValueError, OSError, BadZipFile, EOFError, zlib.error, csv.Error, KeyError,
            IndexError, TypeError, AttributeError) as error:
        report = dict(verdict='fail', reason=str(error))
    args.outfile.write_text(json.dumps(report, indent=2) + '\n')
    return {'pass': 0, 'fail': 1, 'not_evaluated': 2}[report['verdict']]


if __name__ == '__main__':
    raise SystemExit(main())
