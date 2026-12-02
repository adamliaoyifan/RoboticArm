"""One recorder snapshot per authorized initial observation boundary.

The caller owns the recorder and product process. This passive collector never
adds a view, repeats a mutation, or turns receipt acknowledgement into coverage.
Actual bag bytes are qualified separately by lidar_evidence.py.
"""
import json
from pathlib import Path
import time


MAX_INITIAL_OBSERVATION_SNAPSHOTS = 4  # At most three explicit views + pickup.


class ObservationSnapshots:
    def __init__(self, run, flush, *, clock=time.monotonic, max_snapshots=MAX_INITIAL_OBSERVATION_SNAPSHOTS):
        if type(max_snapshots) is not int or not 1 <= max_snapshots <= 5:
            raise ValueError('INVALID_INITIAL_OBSERVATION_SNAPSHOT_CAP')
        self.max_snapshots = max_snapshots
        self.run = Path(run)
        self.flush = flush
        self.clock = clock
        self.receipts = []
        self.attempted = set()
        self.journal_read_errors = 0
        self.errors = []

    def _save(self):
        result = dict(schema='initial-observation-snapshots-v1', receipts=self.receipts,
            journal_read_errors=self.journal_read_errors, errors=self.errors,
            complete=not self.errors and all(r.get('success') is True for r in self.receipts),
            maximum_snapshots=self.max_snapshots)
        temporary = self.run/'observation_snapshots.pending'
        temporary.write_text(json.dumps(result, indent=2)+'\n')
        temporary.replace(self.run/'observation_snapshots.json')

    def poll(self):
        try:
            driver = json.loads((self.run/'driver/manifest.json').read_text())
            stages = driver['stages']
            if not isinstance(stages, list):
                raise ValueError('STAGES_LIST_REQUIRED')
        except (OSError, ValueError, KeyError, TypeError):
            self.journal_read_errors += 1
            return
        for index, row in enumerate(stages):
            if not isinstance(row, dict):
                continue
            name = row.get('stage', '')
            if not isinstance(name, str) or not (
                    name.startswith('observe_') or name in (
                        'return_pick_observe', 'entry_survey_view', 'entry_survey_return_pick')):
                continue
            if row.get('outcome') != 'pass' or index in self.attempted:
                continue
            # Claim before the RPC: timeout/discovery failure cannot authorize
            # another snapshot on a later journal poll.
            self.attempted.add(index)
            if len(self.receipts) >= self.max_snapshots:
                if 'INITIAL_OBSERVATION_SNAPSHOT_LIMIT' not in self.errors:
                    self.errors.append('INITIAL_OBSERVATION_SNAPSHOT_LIMIT')
                self._save()
                continue
            receipt = dict(stage_index=index, stage=name, stage_begin=row.get('begin'),
                stage_elapsed_s=row.get('elapsed_s'), started_monotonic_s=self.clock(),
                success=False, reason='SNAPSHOT_PENDING')
            self.receipts.append(receipt)
            self._save()
            try:
                result = self.flush()
                receipt.update(success=result.get('success') is True,
                               reason=result.get('reason', ''))
            except Exception as error:
                receipt['reason'] = type(error).__name__+':'+str(error)
            receipt['finished_monotonic_s'] = self.clock()
            if receipt['success'] is not True:
                self.errors.append('INITIAL_OBSERVATION_SNAPSHOT_FAILED:'+name)
            self._save()

    def finish(self):
        self.poll()
        self._save()
        return json.loads((self.run/'observation_snapshots.json').read_text())
