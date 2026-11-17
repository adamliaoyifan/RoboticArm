#!/usr/bin/env python3
"""Exercise one real offline judge command against healthy and negative controls.

This checks the declared control matrix and file stability, not product truth or
statistical reliability. See docs/architecture/validation.md for its boundary.
"""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time


def load_json(path):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f'duplicate JSON key: {key}')
            result[key] = value
        return result

    def nonfinite(value):
        raise ValueError(f'nonfinite JSON value: {value}')

    return json.loads(Path(path).read_text(), object_pairs_hook=unique,
                      parse_constant=nonfinite)


def digest(path):
    with Path(path).open('rb') as stream:
        hasher = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            hasher.update(chunk)
        return hasher.hexdigest()


def snapshot(paths):
    return {str(path): digest(path) if path.is_file() else None for path in paths}


def pointer(document, path):
    if not isinstance(path, str) or not path.startswith('/'):
        raise ValueError('JSON pointers must start with /')
    for part in path[1:].split('/'):
        key = part.replace('~1', '/').replace('~0', '~')
        document = document[int(key)] if isinstance(document, list) else document[key]
    return document


def prepare(config_path):
    config = load_json(config_path)
    if not isinstance(config, dict) or config.get('schema') != 'gate-controls-v1':
        raise ValueError('expected gate-controls-v1 object')
    command = config.get('command')
    if (not isinstance(command, list) or not command or
            not all(isinstance(value, str) and value for value in command) or
            not any('{input}' in value for value in command)):
        raise ValueError('command must be argv with an {input} placeholder')
    base = config_path.parent
    cwd = (base / config.get('cwd', '.')).resolve()
    if not cwd.is_dir():
        raise ValueError('cwd does not exist')
    executable = shutil.which(command[0], path=os.environ.get('PATH'))
    if '/' in command[0]:
        executable = os.path.abspath(cwd / command[0])
    if not executable or not Path(executable).is_file():
        raise ValueError('command executable not found')
    command[0] = executable
    tracked = config.get('tracked_files')
    if not isinstance(tracked, list) or not tracked or not all(isinstance(p, str) for p in tracked):
        raise ValueError('declare nonempty tracked_files for judge and dependencies')
    # Keep the declared path, rather than only its current symlink target, so
    # retargeting an installed entry is visible at the next hash check.
    paths = {config_path, Path(__file__).absolute(), Path(os.path.abspath(executable))}
    paths.update(Path(os.path.abspath(base / path)) for path in tracked)
    cases = config.get('cases')
    if not isinstance(cases, list) or not cases or not all(isinstance(case, dict) for case in cases):
        raise ValueError('declare healthy and negative cases')
    kinds, names, healthy_values = set(), set(), set()
    for case in cases:
        name = case.get('id')
        if not isinstance(name, str) or not re.fullmatch(r'[a-zA-Z0-9_-]+', name) or name in names:
            raise ValueError('case ids must be unique safe directory names')
        names.add(name)
        kind = case.get('kind')
        if kind not in ('healthy', 'negative'):
            raise ValueError('case kind must be healthy or negative')
        kinds.add(kind)
        expected = case.get('expect', {})
        if not isinstance(expected, dict) or not isinstance(expected.get('verdict'), str):
            raise ValueError('case expect must declare a string verdict')
        code = expected.get('exit_code')
        valid_code = type(code) is int and code >= 0
        if not valid_code or (kind == 'healthy' and code != 0) or (kind == 'negative' and code == 0):
            raise ValueError('healthy exit must be 0 and negative exit must be positive')
        if kind == 'healthy':
            if expected['verdict'] not in ('PASS', 'pass'):
                raise ValueError('healthy control must expect PASS or pass')
            healthy_values.add(expected['verdict'])
        elif not isinstance(expected.get('reason_contains'), str) or not expected['reason_contains']:
            raise ValueError('each negative control needs a named reason_contains')
        input_path = case.get('input')
        if not isinstance(input_path, str) or not input_path:
            raise ValueError('each case needs an input file')
        case['input_path'] = Path(os.path.abspath(base / input_path))
        paths.add(case['input_path'])
    if kinds != {'healthy', 'negative'} or len(healthy_values) != 1:
        raise ValueError('need healthy and negative controls, with one healthy verdict')
    if any(case['expect']['verdict'] in healthy_values for case in cases if case['kind'] == 'negative'):
        raise ValueError('negative verdict must differ from healthy verdict')
    if any(not path.is_file() for path in paths):
        raise ValueError('a declared dependency or case input is missing')
    timeout = config.get('timeout_s', 30)
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout_s must be positive and finite')
    for key in ('verdict_pointer', 'reason_pointer'):
        if not isinstance(config.get(key), str) or not config[key].startswith('/'):
            raise ValueError(f'{key} must be a JSON pointer')
    return config, cwd, sorted(paths), timeout


def run_case(argv, cwd, directory, timeout):
    """Retain logs and terminate the owned process group on timeout."""
    with (directory / 'stdout.log').open('wb') as stdout, (directory / 'stderr.log').open('wb') as stderr:
        process = subprocess.Popen(argv, cwd=cwd, stdout=stdout, stderr=stderr, start_new_session=True)
        try:
            return process.wait(timeout=timeout), False
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass  # The group may have exited just after the timeout.
            process.wait()
            return process.returncode, True


def evaluate(config_path, output):
    config, cwd, paths, timeout = prepare(config_path)
    output.mkdir(parents=True, exist_ok=False)
    baseline = snapshot(paths)
    shutil.copyfile(config_path, output / 'config.json')
    result = {'schema': 'gate-controls-result-v1', 'scope': 'declared offline judge controls only',
              'command': config['command'], 'cwd': str(cwd), 'files_before': baseline,
              'cases': [], 'passed': False}
    for case in config['cases']:
        directory = output / case['id']
        directory.mkdir()
        shutil.copyfile(case['input_path'], directory / 'input.bin')
        report_path = directory / 'judge.json'
        argv = [value.replace('{input}', str(case['input_path'])).replace('{output}', str(report_path))
                for value in config['command']]
        row = {'id': case['id'], 'kind': case['kind'], 'argv': argv,
               'expected': case['expect'], 'problems': []}
        began = time.monotonic()
        if snapshot(paths) != baseline:
            row['problems'].append('SUBJECT_CHANGED')
        else:
            try:
                code, timed_out = run_case(argv, cwd, directory, timeout)
                row.update(exit_code=code, timed_out=timed_out)
                if timed_out:
                    row['problems'].append('TIMEOUT')
                if code != case['expect']['exit_code']:
                    row['problems'].append('EXIT_CODE_MISMATCH')
                use_output = any('{output}' in value for value in config['command'])
                report = load_json(report_path if use_output else directory / 'stdout.log')
                row['verdict'] = pointer(report, config['verdict_pointer'])
                if row['verdict'] != case['expect']['verdict']:
                    row['problems'].append('VERDICT_MISMATCH')
                if case['kind'] == 'negative':
                    reason = pointer(report, config['reason_pointer'])
                    # Structured rule arrays are matched entry by entry; no stringification
                    # of unrelated JSON fields can satisfy a rejection reason.
                    reasons = [reason] if isinstance(reason, str) else reason
                    if (not isinstance(reasons, list) or
                            not any(isinstance(value, str) and case['expect']['reason_contains'] in value
                                    for value in reasons)):
                        row['problems'].append('EXPECTED_RULE_NOT_HIT')
            except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
                row['problems'].append(f'INVALID_RESULT: {type(error).__name__}: {error}')
        row['elapsed_wall_s'] = time.monotonic() - began
        after = snapshot(paths)
        if after != baseline and 'SUBJECT_CHANGED' not in row['problems']:
            row['problems'].append('SUBJECT_CHANGED')
        row['passed'] = not row['problems']
        result['cases'].append(row)
        # Preserve the first mutation; never silently score subsequent cases on it.
        if after != baseline:
            break
    result['files_after'] = snapshot(paths)
    result['passed'] = len(result['cases']) == len(config['cases']) and all(row['passed'] for row in result['cases'])
    (output / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        result = evaluate(args.config.resolve(), args.output.resolve())
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(json.dumps({'passed': False, 'configuration_error': str(error)}))
        return 2
    print(json.dumps({'passed': result['passed'], 'cases': len(result['cases']),
                      'result': str(args.output / 'result.json')}))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
