"""Check the pinned inputs before launching any stage. Keep partial output on failure."""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time


def verify_files(root, checksum):
    inputs = {}
    for row in checksum.read_text().splitlines():
        expected, name = row.split(maxsplit=1)
        path = root / name
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for block in iter(lambda: stream.read(2**20), b''):
                digest.update(block)
        if digest.hexdigest() != expected:
            raise ValueError(f'checksum mismatch: {path}')
        inputs[name] = expected
    if not inputs:
        raise ValueError(f'empty checksum file: {checksum}')
    return inputs


def reserve(out):
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise FileExistsError(f'output must be empty: {out}')
    (out / 'events.jsonl').touch(exist_ok=False)


def run(out, name, command, *, cwd=None, env=None, stdout=None):
    start = time.monotonic()
    with (out / (name+'.log')).open('xb') as log:
        result = subprocess.run(command, cwd=cwd, env=env, stderr=log,
                                stdout=log if stdout is None else stdout)
    event = dict(stage=name, command=list(map(str, command)), cwd=str(cwd or Path.cwd()),
                 seconds=time.monotonic()-start, status=result.returncode)
    with (out/'events.jsonl').open('a') as stream:
        print(json.dumps(event), file=stream)
    result.check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parent', required=True)
    parser.add_argument('--id', required=True, choices=['F00','F01','F02'])
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--inputs', type=Path, default=Path.home())
    parser.add_argument('--plan', type=Path, default=os.getenv('G6_PLAN'), required='G6_PLAN' not in os.environ)
    args = parser.parse_args()
    out = args.out.resolve()
    reserve(out)
    head = subprocess.check_output(['git','rev-parse','HEAD'], text=True).strip()
    dirty = subprocess.check_output(['git','status','--porcelain'], text=True).splitlines()
    report = dict(head=head, parent=args.parent, dirty=dirty, python=sys.version,
                  environment=platform.platform(), command=sys.argv, started=datetime.now(timezone.utc).isoformat())
    try:
        if not __debug__:
            raise ValueError('verification requires Python assertions')
        if dirty or args.parent != subprocess.check_output(['git','rev-parse','HEAD^'], text=True).strip():
            raise ValueError('expected clean commit and its exact parent')
        verify_files(args.plan, args.plan/'PLAN.sha256')
        report['inputs'] = verify_files(args.inputs, args.plan/'INPUTS.sha256')
        stage = importlib.import_module(args.id.lower())
        metrics = stage.check(out, args, list(args.inputs / p for p in report['inputs']))
        (out/'metrics.json').write_text(json.dumps(metrics, indent=2))
        report['functional'] = 'passed'
    except BaseException as error:
        report.update(functional='failed', error=str(error))
        raise
    finally:
        report['ended'] = datetime.now(timezone.utc).isoformat()
        (out/'manifest.json').write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
