#!/usr/bin/env python3
"""Freeze the existing sensor ring at failure, and audit each required topic.

Snapshot ownership stays in simulation.py. Bag-wide duration is not coverage:
latched /tf_static can predate every retained camera frame by many minutes.
"""
import argparse
import bisect
import gzip
import hashlib
import json
from pathlib import Path
import sqlite3

REQUIRED_TOPICS = ('/camera/color/image_raw', '/camera/depth/image_raw',
                   '/camera/depth/camera_info', '/joint_states', '/tf')
PRE_NS = 10_000_000_000
POST_NS = 5_000_000_000
MAX_GAP_NS = 1_000_000_000  # Diagnostic missing-window bound, not sensor accuracy.


def read_json(path):
    return json.loads(path.read_text())


def completed_entry_survey(driver):
    """Only a terminal survey without product work can waive a failure window."""
    stages = driver.get('stages', [])
    return (driver.get('capture_complete') is True
        and driver.get('outcome') == 'ENTRY_SURVEY_COMPLETE'
        and driver.get('product') == 'not_evaluated'
        and driver.get('completed_boxes') == []
        and any(r.get('stage') == 'entry_survey' and r.get('outcome') == 'pass' for r in stages)
        and not any(any(marker in r.get('stage', '') for marker in ('prepare', 'spawn', 'execute'))
                    for r in stages)
        and all(r.get('stage') == 'entry_survey_view'
                and 'INITIAL_OBSERVATION_IK_REFUSED:' in r.get('reason', '')
                for r in stages if r.get('outcome') == 'refused'))


def skipped_failure_stages(stages):
    """Original failed operation preceding each recovery, in journal order."""
    failures = []
    last_failure = None
    for row in stages:
        if row.get('stage', '').endswith('safe_skip'):
            if last_failure is not None and last_failure not in failures:
                failures.append(last_failure)
            last_failure = None
        elif row.get('outcome') == 'refused':
            last_failure = row
    return failures


def terminal_failure(stages):
    """Do not use capture errors or an earlier, recovered attempt as the trigger."""
    for row in reversed(stages):
        if row.get('stage') == 'failure_stationary_capture':
            continue
        if row.get('outcome') == 'refused':
            return row
        if row.get('outcome') == 'running' or row.get('stage', '').endswith('safe_skip'):
            break
    return None


class FailureSnapshots:
    """Flush the whole failure window after its post interval, at most once.

    Humble's snapshot holds the writer mutex while flushing/splitting storage.
    Flushing at the trigger can itself lose messages inside the window. The
    prehistory gate qualifies retention for both intervals; closed bytes still
    decide completeness. The runner's final snapshot covers an earlier exit.
    """
    def __init__(self, run, flush):
        self.run = Path(run)
        self.flush = flush
        self.trigger = None
        self.post_clock_ns = None
        self.receipts = []
        self.skip_triggers = {}
        self.journal_read_errors = 0

    def _save(self):
        value = dict(trigger=self.trigger, post_clock_ns=self.post_clock_ns,
                     receipts=self.receipts, skip_triggers=self.skip_triggers,
                     journal_read_errors=self.journal_read_errors)
        temporary = self.run/'failure_snapshots.pending'
        temporary.write_text(json.dumps(value, indent=2)+'\n')
        temporary.replace(self.run/'failure_snapshots.json')

    def _snapshot(self, phase, trigger_id=None):
        # An unacknowledged mutation is not retried. The final byte audit is
        # independent and a failed receipt remains a capture failure.
        result = dict(success=False, reason='SNAPSHOT_INTERRUPTED')
        try:
            result = self.flush()
        except (Exception, KeyboardInterrupt) as error:
            result = dict(success=False, reason=type(error).__name__+':'+str(error))
            if isinstance(error, KeyboardInterrupt):
                raise
        finally:
            self.receipts.append(dict(phase=phase, trigger_id=trigger_id, **result))
            self._save()

    def poll(self):
        try:
            driver = read_json(self.run/'driver/manifest.json')
            stages = driver['stages']
            hold = next((r for r in stages if r.get('stage') == 'failure_stationary_capture'), None)
            failure = terminal_failure(stages)
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            self.journal_read_errors += 1
            return
        if self.trigger is None and hold is not None and failure is not None:
            self.trigger = failure
            self._save()
        skip_failures = skipped_failure_stages(stages)
        if self.trigger is None and not skip_failures:
            return
        try:
            clock = read_json(self.run/'metrics/health.json')['last_sim_ns']
            if type(clock) is not int:
                return
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return
        for failure in skip_failures:
            key = failure['stage']+':'+str(failure['begin'])
            if key not in self.skip_triggers:
                self.skip_triggers[key] = dict(failure=failure,
                    post_clock_ns=clock+POST_NS+MAX_GAP_NS, completed=False)
                self._save()
            pending = self.skip_triggers[key]
            if not pending['completed'] and clock >= pending['post_clock_ns']:
                pending['completed'] = True  # Never retry an ambiguous flush.
                self._snapshot('skip_post', key)
        if self.trigger is None:
            return
        if self.post_clock_ns is None:
            # Include the boundary sensor sample before blocking the recorder.
            self.post_clock_ns = clock+POST_NS+MAX_GAP_NS
            self._save()
        if clock >= self.post_clock_ns and not any(r.get('trigger_id') is None for r in self.receipts):
            self._snapshot('post')


def read_bag_samples(run):
    """Index closed timestamps and hash each stored bag once, with bounded I/O."""
    stamps={name:[] for name in REQUIRED_TOPICS};files=[]
    for path in sorted((run/'sensor_window').glob('*.db3')):
        with sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True) as database:
            for name in REQUIRED_TOPICS:
                stamps[name].extend(row[0] for row in database.execute(
                    'select timestamp from messages join topics on messages.topic_id=topics.id '
                    'where topics.name=? order by timestamp',(name,)))
        digest=hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda:stream.read(1024*1024),b''):digest.update(chunk)
        files.append(dict(file=str(path.relative_to(run)),bytes=path.stat().st_size,sha256=digest.hexdigest()))
    return {name:sorted(set(times)) for name,times in stamps.items()},files


def read_clock_brackets(run, failures):
    """One streaming trace pass; retain only adjacent records for each failure."""
    clocks=[int((failure['begin']+failure['elapsed_s'])*1e9) for failure in failures]
    brackets=[[None,None] for _ in failures]
    with gzip.open(run/'metrics/trace.jsonl.gz','rt') as stream:
        for line in stream:
            row=json.loads(line)
            if row.get('kind')!='joints':continue
            for clock,pair in zip(clocks,brackets):
                if pair[1] is not None:continue
                if row['monotonic_ns']<=clock:pair[0]=row
                elif pair[0] is not None:pair[1]=row
            if all(pair[1] is not None for pair in brackets):break
    return brackets


def audit_single_window(run, *, failure=None, bag_samples=None, clock_bracket=None):
    """Use closed bag timestamps and adjacent actual joint-clock observations."""
    run = Path(run).resolve()
    if run.name == 'manifest.json' and run.is_file():
        run = run.parent
    result = dict(schema='failure-window-v1', scope='failure sensor window only',
                  verdict='INCOMPLETE', reasons=[], topics={}, minimum_pre_s=10,
                  minimum_post_s=5, maximum_window_gap_s=1)
    reasons = result['reasons']
    try:
        owner = read_json(run/'manifest.json')
        if not (run/'driver/manifest.json').is_file():
            if not any(r.get('stage') == 'driver' for r in owner['stages']):
                result.update(verdict='not_evaluated', reasons=['PRODUCT_DRIVER_NOT_STARTED'])
                return result
        driver = read_json(run/'driver/manifest.json')
        # A pre-pick refusal can be recovered within the authorized cycle.
        # Keep that attempt in the journal without requiring a terminal failure
        # window for a completed campaign. A failure hold contradicts success
        # and must still be audited, rather than hidden by the final label.
        completed = (completed_entry_survey(driver) or
                     (driver.get('capture_complete') is True and driver.get('outcome') in
                     ('FULL_CYCLE_PASS', 'TWO_BOX_PASS', 'THREE_BOX_PASS', 'BOX_LIMIT_REACHED')))
        held_failure = any(r.get('stage') == 'failure_stationary_capture'
                           for r in driver['stages'])
        if failure is None and completed and not held_failure:
            recovered = any(r.get('outcome') == 'refused' for r in driver['stages'])
            result.update(verdict='not_evaluated', reasons=[
                'RECOVERED_REFUSALS_ONLY' if recovered else 'NO_REFUSED_STAGE_REACHED'])
            return result
        if failure is None:
            failure = terminal_failure(driver['stages'])
        if failure is None:
            reasons.append('T2_FAILURE_STAGE_MISSING')
            return result
        result['failure_stage'] = failure
        before,after=(read_clock_brackets(run,[failure])[0]
                      if clock_bracket is None else clock_bracket)
        if before is None or after is None:
            reasons.append('T2_FAILURE_CLOCK_BRACKET_MISSING')
            return result
        lower, upper = before['stamp_ns'], after['stamp_ns']
        if (not 0 <= upper-lower <= MAX_GAP_NS
                or not 0 <= after['monotonic_ns']-before['monotonic_ns'] <= MAX_GAP_NS):
            reasons.append('T2_FAILURE_CLOCK_BRACKET_INVALID')
            return result
        result['failure_sim_bracket_ns'] = [lower, upper]
        result['clock_bracket_host_gap_s'] = (after['monotonic_ns']-before['monotonic_ns'])/1e9
        stamps,files=read_bag_samples(run) if bag_samples is None else bag_samples
        if not files:reasons.append('T2_BAG_MISSING')
        result['bag_files']=files
        for name, times in stamps.items():
            if not times:
                reasons.append('T2_TOPIC_MISSING:'+name)
                continue
            pre = (lower-times[0])/1e9
            post = (times[-1]-upper)/1e9
            left = max(0, bisect.bisect_left(times, lower-PRE_NS)-1)
            right = min(len(times), bisect.bisect_right(times, upper+POST_NS)+1)
            window = times[left:right]
            gap = max((b-a for a, b in zip(window, window[1:])), default=0)/1e9
            result['topics'][name] = dict(unique_timestamps=len(times), start_ns=times[0], end_ns=times[-1],
                pre_failure_lower_bound_s=pre, post_failure_lower_bound_s=post, maximum_window_gap_s=gap)
            if pre < 10:
                reasons.append('T2_PRE_WINDOW_SHORT:'+name)
            if post < 5:
                reasons.append('T2_POST_WINDOW_SHORT:'+name)
            if gap > MAX_GAP_NS/1e9:
                reasons.append('T2_WINDOW_GAP:'+name)
        snapshots = run/'failure_snapshots.json'
        receipts = read_json(snapshots)['receipts'] if snapshots.is_file() else []
        if (run/'snapshot.json').is_file():
            receipts.append(read_json(run/'snapshot.json'))
        if 'exception_snapshot' in owner:
            receipts.append(owner['exception_snapshot'])
        if owner.get('snapshot_exit_code', 0) != 0 or any(row.get('success') is not True for row in receipts):
            reasons.append('T2_SNAPSHOT_RPC_FAILED')
        result['verdict'] = 'PASS' if not reasons else 'INCOMPLETE'
    except (OSError, EOFError, ValueError, OverflowError, KeyError, TypeError, AttributeError, sqlite3.Error) as error:
        reasons.append('T2_INPUT_UNAVAILABLE:'+type(error).__name__+':'+str(error))
    return result


def audit_window(run):
    """Every skipped operation retains its own failure window, even on success."""
    run = Path(run).resolve()
    if run.name == 'manifest.json' and run.is_file():
        run = run.parent
    try:
        driver = read_json(run/'driver/manifest.json')
        stages = driver['stages']
        failures = skipped_failure_stages(stages)
        if len(failures) != sum(row.get('stage','').endswith('safe_skip') for row in stages):
            return dict(schema='failure-window-v2', verdict='INCOMPLETE', windows=[],
                        reasons=['T2_FAILURE_STAGE_MISSING'])
        if not failures:
            return audit_single_window(run)
        completed = (driver.get('capture_complete') is True
                     and driver.get('outcome') == 'BOX_SEQUENCE_PROCESSED_WITH_SKIPS')
        if not completed or any(row.get('stage') == 'failure_stationary_capture' for row in stages):
            terminal = terminal_failure(stages)
            if terminal is None:
                return dict(schema='failure-window-v2', verdict='INCOMPLETE', windows=[],
                            reasons=['T2_FAILURE_STAGE_MISSING'])
            failures.append(terminal)
        samples=read_bag_samples(run)
        brackets=read_clock_brackets(run,failures)
        windows = [audit_single_window(run, failure=row,bag_samples=samples,clock_bracket=bracket)
                   for row,bracket in zip(failures,brackets)]
        reasons = [str(index)+':'+reason for index, window in enumerate(windows)
                   for reason in window['reasons']]
        return dict(schema='failure-window-v2', scope='each skipped and terminal failure',
            verdict='PASS' if all(w['verdict']=='PASS' for w in windows) else 'INCOMPLETE',
            reasons=reasons, windows=windows)
    except (OSError, ValueError, OverflowError, KeyError, TypeError, AttributeError, EOFError, sqlite3.Error) as error:
        if 'failures' in locals() and failures:
            return dict(schema='failure-window-v2',verdict='INCOMPLETE',windows=[],
                reasons=['T2_INPUT_UNAVAILABLE:'+type(error).__name__+':'+str(error)])
        return audit_single_window(run)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit_window(args.run)
    with args.output.open('x') as stream:
        stream.write(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
    return 0 if result['verdict'] in ('PASS', 'not_evaluated') else 1


if __name__ == '__main__':
    raise SystemExit(main())
