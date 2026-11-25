"""Reserve an already allocated Q-id; never changes a claim or release."""
import datetime
import fcntl
import hashlib
import json
from pathlib import Path
root = Path(__file__).resolve().parents[6]
ledger = root/'docs/agents/QID_LEDGER.md'
thread = root/'docs/agents/discuss/2026-11-25_1517_uld-entry-engineering-closure-g2.md'
queue = root/'docs/agents/discuss/OPEN.md'
with Path('/tmp/elfin_humble_agents_open.lock').open('a') as handle:
    fcntl.flock(handle, fcntl.LOCK_EX)
    assert thread.is_file()
    rows = [line for line in queue.read_text().splitlines() if line.startswith('| Q-20261125-2 |')]
    assert len(rows) == 1 and thread.name in rows[0]
    before = ledger.read_bytes()
    if b'- Q-20261125-2\n' not in before:
        with ledger.open('ab') as output:
            output.write(b'\n- Q-20261125-2\n')
    after = ledger.read_bytes()
record = dict(time=datetime.datetime.now().astimezone().isoformat(), id='Q-20261125-2',
    before_sha256=hashlib.sha256(before).hexdigest(), after_sha256=hashlib.sha256(after).hexdigest(),
    scope='Append-only reservation of existing queued task under mailbox lock; no release or Claim edits')
(Path(__file__).resolve().parent/'coordination_ledger_repair.json').write_text(json.dumps(record, indent=2)+'\n')
print(record['scope'])
