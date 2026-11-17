#!/usr/bin/env python3
"""Build a synthetic fixture, invoke the official gate, preserve every byte."""
import json
from pathlib import Path
import sys

from control_fixtures import build_fixture, run_gate


def main():
    case = json.loads(Path(sys.argv[1]).read_text())['case']
    output = Path(sys.argv[2])
    root = output.parent / 'fixture'
    root.mkdir()
    build_fixture(root, case)
    process = run_gate(root)
    (output.parent / 'checker.stdout').write_text(process.stdout)
    (output.parent / 'checker.stderr').write_text(process.stderr)
    report = json.loads(process.stdout)
    report['actual_cli'] = ['bash', 'scripts/check_agent_contract.sh', '--notes-json', 'docs/agents/eng/2026-11-01_1200_fixture.md']
    report['actual_cwd'] = str(root)
    report['actual_exit_code'] = process.returncode
    output.write_text(json.dumps(report, indent=2) + '\n')
    return process.returncode


if __name__ == '__main__':
    raise SystemExit(main())
