"""Read-only native identity gate for an isolated client-only A/B campaign."""
import argparse
import hashlib
import json
from pathlib import Path

NODES = ('grasp_local_check_node', 'snapshot_joint_path_node', 'validate_route_node')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, help='JSON with absolute base and candidate prefixes')
    parser.add_argument('--base', type=Path)
    parser.add_argument('--candidate', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.input:
        if args.base or args.candidate:
            parser.error('use either --input or explicit prefixes')
        spec = json.loads(args.input.read_text())
        args.base, args.candidate = Path(spec['base']), Path(spec['candidate'])
    if args.base is None or args.candidate is None:
        parser.error('both native prefixes are required')
    rows, errors = [], []
    for name in NODES:
        relative = Path('luggage_planning/lib/luggage_planning') / name
        paths = (args.base / relative, args.candidate / relative)
        hashes = [hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None for p in paths]
        if None in hashes:
            errors.append('NATIVE_BINARY_MISSING:' + name)
        elif hashes[0] != hashes[1]:
            errors.append('NATIVE_BINARY_MISMATCH:' + name)
        rows.append(dict(name=name, base=str(paths[0]), candidate=str(paths[1]),
                         base_sha256=hashes[0], candidate_sha256=hashes[1]))
    result = dict(verdict='FAIL' if errors else 'PASS', errors=errors, binaries=rows)
    with args.output.open('x') as stream:
        stream.write(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(verdict=result['verdict'], errors=errors)))
    return 1 if errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
