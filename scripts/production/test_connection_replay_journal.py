"""Bounded journal controls: durable latest rows, linear bytes, refusal atomicity."""
import json
import pytest
from connection_replay_journal import ReplayJournal


def capture(folder, count):
    folder.mkdir()
    charged = []
    journal = ReplayJournal(folder, charged.append)
    report = dict(attempts=[], processes=[], payload_inventory=[], errors=[],
                  expected_attempt_count=count)
    for index in range(count):
        report['attempts'].append(dict(index=index, terminal=False))
        journal.checkpoint(report)
        report['attempts'][-1]['terminal'] = True
        report['payload_inventory'].append(dict(file=str(index)))
        journal.checkpoint(report)
    restored, inventory = {}, []
    for line in (folder/'events.jsonl').read_text().splitlines():
        event = json.loads(line)
        restored[event['attempts']['index']] = event['attempts']['value']
        inventory.extend(event['payload_inventory'])
    assert list(restored.values()) == report['attempts']
    assert inventory == report['payload_inventory']
    assert sum(charged) == journal.metrics()['bytes_written']
    assert json.loads((folder/'progress.json').read_text())['last_attempt']['terminal']
    return journal.metrics()['bytes_written']


def test_linear_bytes_and_latest_rows(tmp_path):
    small = capture(tmp_path/'small', 100)
    large = capture(tmp_path/'large', 200)
    assert large < small*2.2


def test_resource_refusal_writes_nothing(tmp_path):
    def refuse(size):
        raise RuntimeError('EVIDENCE_JOURNAL_RESOURCE_LIMIT')
    journal = ReplayJournal(tmp_path, refuse)
    report = dict(attempts=[], processes=[], payload_inventory=[], errors=[], expected_attempt_count=1)
    with pytest.raises(RuntimeError, match='EVIDENCE_JOURNAL_RESOURCE_LIMIT'):
        journal.checkpoint(report)
    assert not list(tmp_path.iterdir())
    assert journal.inventory_cursor == 0
    assert journal.checkpoints == 0


def test_interrupted_recovery_real_cli_keeps_latest_rows_and_partial_tail(tmp_path):
    import subprocess
    import sys
    from pathlib import Path
    folder=tmp_path/'interrupted';capture(folder,3)
    initial=dict(capture_complete=False,errors=[],attempts=[],processes=[],payload_inventory=[])
    (folder/'manifest.json').write_text(json.dumps(initial))
    with (folder/'events.jsonl').open('ab') as stream:stream.write(b'{"sequence":')
    before=(folder/'events.jsonl').read_bytes();out=tmp_path/'recovered.json'
    result=subprocess.run([sys.executable,str(Path(__file__).with_name('connection_replay_journal.py')),
        '--journal',str(folder),'--output',str(out)],capture_output=True,text=True)
    (tmp_path/'stdout.log').write_text(result.stdout);(tmp_path/'stderr.log').write_text(result.stderr)
    assert result.returncode==0
    report=json.loads(out.read_text())
    assert len(report['attempts'])==3 and all(row['terminal'] for row in report['attempts'])
    assert report['journal_recovery']['partial_final_record']
    assert not report['capture_complete'] and report['errors']==['INCOMPLETE_APPEND_ONLY_RECOVERY']
    assert (folder/'events.jsonl').read_bytes()==before


def test_recovery_rejects_interior_corruption(tmp_path):
    import subprocess
    import sys
    from pathlib import Path
    folder=tmp_path/'interrupted';capture(folder,2)
    (folder/'manifest.json').write_text(json.dumps(dict(capture_complete=False)))
    path=folder/'events.jsonl';path.write_bytes(b'not-json\n'+path.read_bytes())
    out=tmp_path/'recovered.json'
    result=subprocess.run([sys.executable,str(Path(__file__).with_name('connection_replay_journal.py')),
        '--journal',str(folder),'--output',str(out)],capture_output=True,text=True)
    (tmp_path/'stdout.log').write_text(result.stdout);(tmp_path/'stderr.log').write_text(result.stderr)
    assert result.returncode==1 and 'CORRUPT_INTERIOR_JOURNAL_RECORD' in result.stderr
    assert not out.exists()
