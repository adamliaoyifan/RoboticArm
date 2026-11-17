"""Task-local offline command recorder; refuses to overwrite a case."""
import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import time

root = Path(__file__).resolve().parents[5]
evidence = Path(__file__).resolve().parent
name, *command = sys.argv[1:]
record = evidence / (name + '.json')
log = evidence / (name + '.log')
if record.exists() or log.exists():
    raise SystemExit('case already recorded: ' + name)
started = datetime.datetime.now(datetime.timezone.utc).isoformat()
environment = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
tick = time.monotonic()
with log.open('w') as output:
    result = subprocess.run(command, cwd=root, env=environment, stdout=output, stderr=subprocess.STDOUT)
row = dict(argv=command, cwd=str(root), started_at=started, elapsed_seconds=time.monotonic()-tick,
           exit_code=result.returncode, stdout=str(log.relative_to(root)),
           thread_limits={k: environment[k] for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')})
record.write_text(json.dumps(row, indent=2) + '\n')
print(json.dumps(row))
print(''.join(log.read_text(errors='replace').splitlines(keepends=True)[-8:]))
raise SystemExit(result.returncode)
