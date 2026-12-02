"""Installed native fixture controls; not a deployment performance benchmark.

Run through production/run.sh. Every combination gets a fresh native process,
original request/response CDR, log and pytest result. Failures are not retried.
The test copy avoids source-package and repository conftest import leakage.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
from workspace_layout import production_path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
BACKENDS = ('legacy', 'rrt_connect', 'lazy_prm', 'eit_star', 'eirm_star')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--backends', nargs='+', choices=BACKENDS, default=list(BACKENDS))
    parser.add_argument('--seeds', nargs='+', type=int, default=[0])
    parser.add_argument('--direct-check', choices=('on', 'off', 'both'), default='both')
    parser.add_argument('--suite',choices=('v2','v3'),default='v2')
    args = parser.parse_args()
    if any(seed < 0 or seed >= 2147483647 for seed in args.seeds):
        parser.error('seed indices must be in [0,2147483646]')
    directory = args.evidence.resolve()
    directory.mkdir(parents=True, exist_ok=False)
    executable = production_path(ROOT, 'install')/'luggage_planning/lib/luggage_planning/snapshot_joint_path_node'
    source = ROOT/'src/luggage_planning/test/test_snapshot_joint_path_native.py'
    test = directory/'test_connection_controls.py'
    shutil.copyfile(source, test)
    if args.suite=='v3':
        shutil.copyfile(source,directory/'test_snapshot_joint_path_native.py')
        source=ROOT/'src/luggage_planning/test/test_connection_session_native.py'
        test=directory/'test_session_controls.py'
        shutil.copyfile(source,test)
    cases = []
    manifest = dict(scope='synthetic native fixture, no deployment/performance claim',suite=args.suite,
                    executable=str(executable), executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),
                    test_sha256=hashlib.sha256(test.read_bytes()).hexdigest(), cases=cases)
    direct_values = [True, False] if args.direct_check == 'both' else [args.direct_check == 'on']
    for seed in args.seeds:
        for backend in args.backends:
            for direct in direct_values:
                label = f'{backend}_seed{seed}_direct{int(direct)}'
                parameters = dict(connection_backend=backend, connection_direct_check=direct,
                                  connection_random_seed=seed+1)
                env = dict(os.environ, PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',
                           JOINT_NATIVE_CONNECTOR_EXECUTABLE=str(executable),
                           JOINT_NATIVE_EVIDENCE_DIR=str(directory/label),
                           JOINT_NATIVE_CONNECTOR_PARAMETERS=json.dumps(parameters))
                command = [sys.executable, '-m', 'pytest', '-q', '--noconftest', str(test), '--tb=short']
                began = time.monotonic()
                with (directory/(label+'.log')).open('w') as log:
                    result = subprocess.run(command, cwd=directory, env=env,
                                            stdout=log, stderr=subprocess.STDOUT)
                cases.append(dict(label=label, seed_index=seed, parameters=parameters,
                                  command=command, returncode=result.returncode,
                                  elapsed_s=time.monotonic()-began))
                (directory/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
                print(label, result.returncode, flush=True)
    return int(any(case['returncode'] for case in cases))


if __name__ == '__main__':
    raise SystemExit(main())
