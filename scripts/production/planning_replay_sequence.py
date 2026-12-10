"""Run a frozen replay sequence, stopping before the next unit on capture loss.

Commands are argv lists from a local campaign specification. This coordinator
owns only its launched child; it never signals unrelated processes. Runtime
health is checked from each completed unit's durable evidence, before advancing.
"""
import argparse
import json
from pathlib import Path
import subprocess
import time

from planning_runtime_health import inspect_runtime


def run(spec, output):
    output.mkdir(parents=True, exist_ok=False)
    results = []
    errors = []
    for unit in spec['units']:
        if 'revision' in spec:
            revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=spec['cwd'], text=True).strip()
            dirty = subprocess.check_output(['git', 'status', '--porcelain'], cwd=spec['cwd'])
            if revision != spec['revision'] or dirty:
                errors.append('CAMPAIGN_REVISION_OR_DIRTY_STATE_CHANGED')
                break
        folder = Path(unit['folder'])
        started = time.monotonic()
        with (output / (unit['name'] + '.log')).open('x') as log:
            child = subprocess.Popen(unit['command'], cwd=spec['cwd'], stdout=log, stderr=subprocess.STDOUT)
            (output / 'active_process.json').write_text(json.dumps(dict(name=unit['name'], pid=child.pid)))
            code = child.wait()
        manifest_path = folder / 'manifest.json'
        manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
        health = inspect_runtime(folder)
        passed = code == 0 and manifest.get('capture_complete') is True and manifest.get('success') is True and health['verdict'] == 'PASS'
        result = dict(name=unit['name'], exit_code=code, wall_s=time.monotonic()-started,
                      capture_complete=manifest.get('capture_complete'), success=manifest.get('success'),
                      runtime_health=health, passed=passed)
        results.append(result)
        (output / 'progress.json').write_text(json.dumps(results, indent=2))
        if not passed:
            errors.extend(health['errors'])
            if code != 0: errors.append('PRODUCER_EXIT_NONZERO')
            if manifest.get('capture_complete') is not True: errors.append('CAPTURE_INCOMPLETE')
            if manifest.get('success') is not True: errors.append('PREPARATION_NOT_SUCCESSFUL')
            break
    complete = len(results) == len(spec['units']) and bool(results) and all(row['passed'] for row in results)
    return dict(verdict='PASS' if complete else 'FAIL', errors=errors,
                started=len(results), planned=len(spec['units']), results=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = run(json.loads(args.input.read_text()), args.output.parent / 'sequence')
    with args.output.open('x') as stream:
        stream.write(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result))
    return 0 if result['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
