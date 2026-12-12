#!/usr/bin/env python3
"""Summarize a retained three-box run, pickup events or a passive DDS export."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import platform
import sys

from connection_replay_report import percentile
from packing_diagnosis.evidence import read_json
from semantic_assets import digest


WARM_PAIRS = 100
SOURCE_FIELDS = ('camera_epoch', 'instance_id', 'generation', 'source_lower_bound_ns')
STAMP_FIELDS = ('rgb_stamp_ns', 'depth_stamp_ns')


def summary(values):
    return dict(count=len(values), p50=percentile(values, .50), p95=percentile(values, .95))


def nonnegative(value):
    return type(value) is int and value >= 0


def invalid_reason(row):
    if row.get('success') is False:
        return 'timeout' if 'timeout' in str(row.get('reason')).lower() else 'failed'
    if row.get('success') is not True or not row.get('observation_id'):
        return 'missing_result'
    fields = ('started_ns', 'finished_ns', 'source_lower_bound_ns', *STAMP_FIELDS)
    if not all(nonnegative(row.get(field)) for field in fields):
        return 'missing_time'
    if row['finished_ns'] < row['started_ns']:
        return 'reversed_time'
    if min(row[k] for k in STAMP_FIELDS) <= row['source_lower_bound_ns']:
        return 'stale'
    if any(row.get(field) in ('', None) for field in SOURCE_FIELDS):
        return 'missing_identity'
    return None


def observations(rows):
    counts = Counter(warm=0, raw_success=0, eligible=0, failed=0, timeout=0)
    pairs = {}
    cold_ms = []
    requests = set()
    results = set()
    for row in rows:
        error = invalid_reason(row)
        if row.get('phase') == 'cold':
            if error:
                counts['cold_invalid'] += 1
            else:
                cold_ms.append((row['finished_ns'] - row['started_ns']) / 1e6)
            continue
        counts['warm'] += 1
        counts['raw_success'] += row.get('success') is True
        request = row.get('request_id')
        pair = row.get('pair_id', request)
        result = row.get('observation_id')
        if not request or pair in ('', None) or row.get('phase', 'warm') != 'warm':
            counts['missing_request'] += 1
            continue
        if pair in pairs or request in requests or (result and result in results):
            counts['duplicate'] += 1
            pairs[pair] = None
            continue
        requests.add(request)
        if result:
            results.add(result)
        counts[error or 'eligible'] += 1
        pairs[pair] = None if error else row
    return pairs, dict(counts=counts, cold_ms=cold_ms)


def compare(baseline, candidate):
    sides = [observations(rows) for rows in (baseline, candidate)]
    (before, left), (after, right) = sides
    matched = []
    different_inputs = []
    changed_stamps = []
    for key, first in before.items():
        second = after.get(key)
        if not first or not second:
            continue
        if any(first[field] != second[field] for field in SOURCE_FIELDS):
            different_inputs.append(key)
            continue
        if any(first[field] != second[field] for field in STAMP_FIELDS):
            changed_stamps.append(key)
        matched.append(key)
    for data, result in sides:
        rows = [data[key] for key in matched]
        result['missing_pair_ids'] = [key for key in (*before, *after) if key not in data]
        result['elapsed_ms'] = summary([(r['finished_ns'] - r['started_ns']) / 1e6 for r in rows])
        for field in ('client_elapsed_ns', 'compute_ns', 'inference_count'):
            scale = 1e6 if field.endswith('_ns') else 1
            result[field.replace('_ns', '_ms')] = summary(
                [r[field] / scale for r in rows if nonnegative(r.get(field))])
    complete = len(matched) == WARM_PAIRS and all(
        side['counts']['warm'] == WARM_PAIRS for _, side in sides)
    status = 'not_evaluated'
    if complete:
        status = 'pass' if all(right['elapsed_ms'][p] <= left['elapsed_ms'][p] * 1.05
                               for p in ('p50', 'p95')) else 'fail'
    return dict(status=status, scope='Paired warm latency at 105% of supplied baseline',
                required_pairs=WARM_PAIRS, paired=len(matched),
                identity_mismatch=different_inputs, changed_stamps=changed_stamps,
                baseline=left, candidate=right)


def json_lines(path):
    with path.open() as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='mode', required=True)
    inventory = modes.add_parser('inventory', help='audit retained three-box inputs and receipts')
    inventory.add_argument('run', type=Path)
    inventory.add_argument('--model-assets', type=Path)
    inventory.add_argument('--allow-priors', action='store_true')
    latency = modes.add_parser('compare', help='compare 100 warm observation pairs')
    latency.add_argument('baseline', type=Path)
    latency.add_argument('candidate', type=Path)
    traffic = modes.add_parser('traffic', help='count decoded RTPS submessages without ROS readers')
    traffic.add_argument('capture', type=Path)
    traffic.add_argument('packets', type=Path)
    for mode in (inventory, latency, traffic):
        mode.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.mode == 'inventory':
        from orin_perception_inventory import inspect_run
        report = inspect_run(args.run.resolve(), args.model_assets, args.allow_priors)
    elif args.mode == 'traffic':
        from orin_dds_traffic import measure
        report = measure(read_json(args.capture), json_lines(args.packets))
    else:
        report = compare(json_lines(args.baseline), json_lines(args.candidate))
    report.update(command=sys.argv, analysis_host=dict(platform=platform.platform(),
        hostname=platform.node(), python=platform.python_version(), ros=os.getenv('ROS_DISTRO')))
    report['input_sha256'] = {}
    for path in vars(args).values():
        if isinstance(path, Path) and path != args.output and path.is_file():
            report['input_sha256'][str(path)] = digest(path)
    with args.output.open('x') as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write('\n')
    print(args.mode, report['status'], args.output)


if __name__ == '__main__':
    main()
