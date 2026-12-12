"""Pair the two production layout preferences and an optional model on Q."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from research.packing_newton.evaluation.pairs import compare, index, workload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite', choices=['Q'], required=True)
    parser.add_argument('--baseline', choices=['native'], required=True)
    parser.add_argument('--position-ranker', choices=['learned','hybrid','native'], required=True)
    parser.add_argument('--policy-weights', default='')
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--seeds', type=int, nargs='+', default=list(range(32)))
    args = parser.parse_args()
    binary = os.getenv('PACKING_NEWTON_BIN') or shutil.which('packing-newton')
    if not binary or args.workers < 1 or any(s < 0 or s > 35 for s in args.seeds):
        parser.error('requires a Newton installation, positive workers and Q or tuning seeds')
    from luggage_planning.joint_operation.ranker_selection import validate_selection
    scene = json.loads((args.root/'scene.json').read_bytes())
    selection = validate_selection(args.position_ranker, args.policy_weights, 'batched',
                                   scene['geometry_descriptor']['geometry_hash'])
    policies = dict(legacy=[], priority=['--placement-policy','priority'],
                    candidate=['--position-ranker',args.position_ranker,'--policy-weights',args.policy_weights,
                               '--weights-sha256', selection.weights_sha256,
                               '--manifest-sha256', selection.manifest_sha256])
    jobs = workload(args.seeds)
    args.out.mkdir(parents=True)
    (args.out/'manifest.json').write_text(json.dumps(dict(jobs=jobs, model=vars(selection),
        arguments=sys.argv, binary=str(binary), revision=subprocess.check_output(
            ['git','rev-parse','HEAD'], text=True).strip()), indent=2))
    groups = min(args.workers, len(jobs))
    def run(shard):
        name, number = shard
        job_file = args.out/f'{name}-{number}.json'
        job_file.write_text(json.dumps(jobs[number::groups]))
        target = job_file.with_suffix('')
        command = [binary, 'evaluate', '--jobs', str(job_file), '--root', str(args.root),
                   '--out', str(target), *policies[name]]
        with job_file.with_suffix('.log').open('xb') as stream:
            process = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT)
        results = target/'results.jsonl'
        if process.returncode or not results.is_file():
            raise ValueError(f'WORKER_EXIT {job_file} {process.returncode}')
        receipt = json.loads((target/'ready.json').read_bytes())
        if name == 'candidate' and receipt['selection'] != vars(selection):
            raise ValueError('UNEXPECTED_SHARD_MODEL')
        return name, [json.loads(line) for line in results.read_text().splitlines()]

    results = {k: [] for k in policies}
    start = time.monotonic()
    with ThreadPoolExecutor(args.workers) as pool:
        for name, data in pool.map(run, [(name, i) for i in range(groups) for name in policies]):
            results[name].extend(data)
    tables = {name: index(rows, jobs) for name, rows in results.items()}
    summary = dict(elapsed_s=time.monotonic()-start, full_q=sorted(args.seeds)==list(range(32)))
    for name in ('priority','candidate'):
        table = compare(tables['legacy'], tables[name], jobs)
        (args.out/(name+'.json')).write_text(json.dumps(table, indent=2))
        summary[name] = {k:v for k,v in table.items() if k != 'pairs'}
    (args.out/'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary))
    return int(any(summary[name]['counts'].get('infrastructure') for name in ('priority','candidate')))


if __name__ == '__main__':
    raise SystemExit(main())
