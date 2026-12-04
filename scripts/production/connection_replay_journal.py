"""Append-only checkpointing for bounded offline connection evidence.

The manifest is written at startup and completion. During a run each boundary
stores only its current attempt/process and newly retained payload references.
An interrupted run can reconstruct its latest rows by their stable list index.
"""
import json
from pathlib import Path
import time


class ReplayJournal:
    def __init__(self, folder, reserve):
        self.folder = Path(folder)
        self.reserve = reserve
        self.inventory_cursor = 0
        self.bytes_written = 0
        self.checkpoints = 0
        self.write_wall_s = 0.

    def checkpoint(self, report):
        began = time.monotonic()
        event = dict(sequence=self.checkpoints, monotonic_ns=time.monotonic_ns(),
                     payload_inventory=report['payload_inventory'][self.inventory_cursor:])
        for key in ('attempts', 'processes'):
            if report[key]:
                event[key] = dict(index=len(report[key])-1, value=report[key][-1])
        raw = (json.dumps(event, separators=(',', ':'))+'\n').encode()
        progress = dict(schema='connection-replay-progress-v1',
                        attempts=len(report['attempts']), expected=report['expected_attempt_count'],
                        last_attempt=report['attempts'][-1] if report['attempts'] else None,
                        errors=report['errors'], capture_complete=False,
                        journal_bytes=self.bytes_written+len(raw), checkpoints=self.checkpoints+1)
        progress_raw = (json.dumps(progress, separators=(',', ':'))+'\n').encode()
        # Charge both persistent journal bytes and the next progress replacement
        # before changing either file; callers enforce the common evidence cap.
        self.reserve(len(raw)+len(progress_raw))
        with (self.folder/'events.jsonl').open('ab') as stream:
            stream.write(raw)
        temporary = self.folder/'progress.next'
        temporary.write_bytes(progress_raw)
        temporary.replace(self.folder/'progress.json')
        self.inventory_cursor = len(report['payload_inventory'])
        self.bytes_written += len(raw)+len(progress_raw)
        self.checkpoints += 1
        self.write_wall_s += time.monotonic()-began

    def metrics(self):
        return dict(checkpoints=self.checkpoints, bytes_written=self.bytes_written,
                    write_wall_s=self.write_wall_s, history_serialization='startup_and_completion_only')


def recover(folder):
    """Read an interrupted checkpoint stream without changing original evidence."""
    import hashlib
    folder=Path(folder)
    report=json.loads((folder/'manifest.json').read_bytes())
    # A completed, final manifest is already authoritative. Recovery is not a
    # way to relabel a completed generation or merge independent attempts.
    if report.get('capture_complete'):
        raise ValueError('RECOVERY_REQUIRES_INCOMPLETE_GENERATION')
    raw=(folder/'events.jsonl').read_bytes()
    report['attempts']=[];report['processes']=[];report['payload_inventory']=[]
    lines=raw.splitlines(keepends=True);last_sequence=-1;partial=False
    for index,line in enumerate(lines):
        try:event=json.loads(line)
        except json.JSONDecodeError:
            if index!=len(lines)-1 or line.endswith(b'\n'):
                raise ValueError('CORRUPT_INTERIOR_JOURNAL_RECORD')
            partial=True;break
        if event['sequence']!=last_sequence+1:
            raise ValueError('JOURNAL_SEQUENCE_GAP')
        for key in ('attempts','processes'):
            if key not in event:continue
            row=event[key];position=row['index']
            if position==len(report[key]):report[key].append(row['value'])
            elif 0<=position<len(report[key]):report[key][position]=row['value']
            else:raise ValueError('JOURNAL_ROW_INDEX_GAP')
        report['payload_inventory'].extend(event['payload_inventory'])
        last_sequence=event['sequence']
    report['capture_complete']=False
    report['errors']=list(report.get('errors',[]))+['INCOMPLETE_APPEND_ONLY_RECOVERY']
    report['journal_recovery']=dict(sha256=hashlib.sha256(raw).hexdigest(),
        complete_records=last_sequence+1,partial_final_record=partial,
        authority='Diagnostic reconstruction only; no completed matrix or execution authority.')
    return report


def main():
    import argparse
    parser=argparse.ArgumentParser(description='Recover interrupted indexed replay evidence read-only.')
    parser.add_argument('--journal',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();report=recover(args.journal)
    with args.output.open('x') as stream:stream.write(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(attempts=len(report['attempts']),capture_complete=False,
                         recovery=report['journal_recovery'])))
    return 0


if __name__=='__main__':raise SystemExit(main())
