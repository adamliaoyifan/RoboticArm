#!/usr/bin/env python3
"""Bind read-only archived measurements; never query a simulator or robot."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE = RUN/'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'


def main():
    trace = json.loads((ROOT/'measured_hit_trace_typed_epoch.json').read_text())
    inputs = [Path(item['path']) for item in trace['input_files']]
    inputs.extend([RUN/'build_receipt.json', RUN/'driver/0111_prepare_request.cdr',
                   RUN/'driver/prepare_trace.json', STORE/'branches.jsonl'])
    inputs.extend(sorted(STORE.glob('*.json.gz')))
    rows = []
    with (ROOT/'external_inputs.sha256').open('w') as stream:
        for path in inputs:
            before = path.stat()
            digest = hashlib.sha256()
            with path.open('rb') as source:
                for chunk in iter(lambda: source.read(4*1024*1024), b''):
                    digest.update(chunk)
            after = path.stat()
            if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
                raise RuntimeError('ARCHIVED_INPUT_CHANGED_DURING_HASH:'+str(path))
            identity = digest.hexdigest()
            stream.write(identity+'  '+str(path)+'\n')
            rows.append(dict(path=str(path), bytes=before.st_size, sha256=identity))
    (ROOT/'external_inputs.json').write_text(json.dumps(dict(
        scope='read-only prior-run inputs; raw measurements remain at archived paths',
        files=len(rows), bytes=sum(row['bytes'] for row in rows), inputs=rows), indent=2)+'\n')
    print(json.dumps(dict(files=len(rows), bytes=sum(row['bytes'] for row in rows))))


if __name__ == '__main__':
    main()
