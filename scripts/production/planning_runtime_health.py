"""Reject a scored replay with missing native liveness observations.

Uses the existing collector's per-process memory samples. A missing RSS value is
an observation gap, never zero memory and never a qualified healthy interval.
This is an environment gate, separate from layout, certification and speed.
"""
import argparse
import json
from pathlib import Path

NAMES = {'grasp_local_check_node', 'snapshot_joint_path_node', 'validate_route_node'}


def inspect_runtime(folder):
    folder = Path(folder)
    manifest = folder / 'manifest.json'
    memory = folder / 'memory.jsonl'
    if not manifest.is_file() or not memory.is_file():
        return dict(verdict='NOT_EVALUATED', errors=['RUNTIME_MEMORY_MISSING'], samples=0)
    metadata = json.loads(manifest.read_text())
    nodes = metadata.get('processes', [])
    if len(nodes) != 3 or {node.get('name') for node in nodes} != NAMES:
        return dict(verdict='FAIL', errors=['NATIVE_PROCESS_INVENTORY_MISMATCH'], samples=0)
    expected = {node['pid'] for node in nodes}
    if len(expected) != 3:
        return dict(verdict='FAIL', errors=['NATIVE_PID_IDENTITY_MISMATCH'], samples=0)
    samples = [json.loads(line) for line in memory.read_text().splitlines() if line.strip()]
    if not samples:
        return dict(verdict='NOT_EVALUATED', errors=['RUNTIME_MEMORY_EMPTY'], samples=0)
    errors, gaps = set(), []
    for index, sample in enumerate(samples):
        native = sample.get('native', [])
        if len(native) != 3 or {row.get('pid') for row in native} != expected:
            errors.add('NATIVE_SAMPLE_IDENTITY_MISMATCH')
        missing = [row.get('pid') for row in native if 'VmRSS' not in row]
        if missing:
            errors.add('NATIVE_LIVENESS_GAP')
            gaps.append(dict(sample=index, monotonic_ns=sample.get('monotonic_ns'), pids=missing))
        if 'VmRSS' not in sample.get('host', {}):
            errors.add('HOST_MEMORY_GAP')
    return dict(verdict='FAIL' if errors else 'PASS', errors=sorted(errors),
                samples=len(samples), gap_count=len(gaps), first_gap=gaps[0] if gaps else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True, help='JSON with the recorded replay folder')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    spec = json.loads(args.input.read_text())
    result = inspect_runtime(spec['folder'])
    with args.output.open('x') as stream:
        stream.write(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result))
    return 0 if result['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
