"""Normalize the official CLI output for gate-controls; never call its helpers."""
import json
from pathlib import Path
import subprocess
import sys
root, source, output = map(Path, sys.argv[1:])
command = [sys.executable, str(root/'scripts/check_frame_contracts.py'), '--mode', 'baseline', '--inventory', str(source), '--output', str(output.parent/'official')]
process = subprocess.run(command, cwd=root, capture_output=True, text=True, timeout=30)
(output.parent/'official.stdout').write_text(process.stdout)
(output.parent/'official.stderr').write_text(process.stderr)
summary = json.loads((output.parent/'official/summary.json').read_text())
result = dict(verdict='PASS' if process.returncode == 0 and summary['baseline_pass'] else 'FAIL', rules=summary['errors'], command=command, returncode=process.returncode, raw_summary=summary)
output.write_text(json.dumps(result, indent=2)+'\n')
sys.exit(process.returncode)
