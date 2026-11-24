"""Run installed tests and compare exact testcase identities; never count skips."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=False)
inputs = Path(__file__).resolve().parent
root = Path.cwd()
settings = json.loads((inputs/'regression_inputs.json').read_text())
env = dict(os.environ, ELFIN_CONTROL_RUN_RECORD=str(args.output/'imports.json'))
command = [sys.executable, str(inputs/'run_installed_controls.py'), *settings['files'],
           '-k', 'not '+settings['exclude'], '--junitxml='+str(args.output/'regression.xml')]
with (args.output/'regression.log').open('w') as log:
    result = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=900)
cases = ET.parse(args.output/'regression.xml').findall('.//testcase')
actual = [c.attrib['classname']+'::'+c.attrib['name'] for c in cases]
expected = settings['expected_ids']
bad = [c.attrib for c in cases if len(c)]
report = dict(command=command, exit_code=result.returncode, expected_count=len(expected),
              actual_count=len(actual), missing=sorted(set(expected)-set(actual)),
              extra=sorted(set(actual)-set(expected)), duplicate_count=len(actual)-len(set(actual)),
              nonpassing=bad)
report['passed'] = (result.returncode == 0 and not bad and not report['missing']
                    and not report['extra'] and not report['duplicate_count'])
(args.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
print(json.dumps(report))
raise SystemExit(0 if report['passed'] else 1)
