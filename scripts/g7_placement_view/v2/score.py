"""Offline replay of draw receipts against the publisher's original stamps."""
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import statistics
import sys


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def stats(label, values):
    ordered = sorted(values)
    p95 = ordered[math.ceil(.95*len(values))-1]
    print(label, len(values), 'min, median, p95, max', ordered[0], statistics.median(values),
          p95, ordered[-1])
    return p95


def score_live(out, phase, inject):
    sent = {(row['key'],row['stamp']):row for row in rows(out/'published.jsonl')}
    draws = rows(out/'frames.jsonl')
    first = {}
    if inject:
        next(row for row in draws if row.get('arm'))['arm'][0] += 1
    for frame in draws:
        for source in ('joints','detection'):
            stamp = frame.get(source)
            if stamp:
                first.setdefault((source,stamp),frame)
        if frame.get('arm'):
            source = sent['joints',frame['joints']]
            assert math.isclose(frame['arm'][0], math.degrees(source['angle'])), (
                'JOINT_MISMATCH', source, frame)
        if frame.get('box'):
            source = sent['detection',frame['detection']]
            assert frame['box']['center']==[source['x'],0.,.21], ('BOX_MISMATCH',source,frame)
            assert source['generation']==frame['generation']
    process, = rows(out/'processes.jsonl')
    assert list(process['collectors'].values())==[0]
    assert process['paths']['/study/open']==1 and not process['paths'].get('/study/confirm')
    assert not process['paths'].get('/live/boxes')
    with (out/'side_effects.csv').open() as stream:
        effects = list(csv.DictReader(stream))
    assert {r['kind'] for r in effects}=={'execution','map_commit','registration','vacuum'}
    assert all(r['actual']=='0' and r['offline_sentinel']=='1' for r in effects)
    measured = defaultdict(dict)
    for event in rows(out/'timing.jsonl'):
        source = event['source']
        key = source,event['stamp']
        ms = (first[key]['received']-sent[key]['ns'])/1e6
        assert ms==event['ms']
        if phase=='perf' and event['round']==0:
            continue
        measured[source][event['round'],event['step']] = ms
    for key, limit in [('joints',250), ('detection',750)]:
        assert len(measured[key])==(20 if phase=='perf' else 4)
        p95 = stats(key, measured[key].values())
        if phase=='perf':
            assert p95<=limit, (key,p95,limit)


def score_passive(out):
    timings = defaultdict(list)
    for row in rows(out/'events.jsonl'):
        if row['label'][1:].isdigit():
            timings[row['label'][0]].append(row['ms'])
    assert all(len(timings[key])==50 for key in 'TPC')
    latencies = {k:stats('passive '+k,v) for k,v in timings.items()}
    assert latencies['C']<=1.10*min(latencies['P'],latencies['T'])
    if (out/'memory.csv').exists():
        peaks = defaultdict(list)
        for tag, peak in csv.reader((out/'memory.csv').read_text().splitlines()):
            if tag[1:].isdigit():
                peaks[tag[0]].append(int(peak))
        assert all(len(peaks[key])==5 for key in 'TPC')
        assert max(peaks['C'])<=1.15*min(max(peaks['T']),max(peaks['P']))
    else:
        print('cgroup v2 memory.peak not_evaluated')


if __name__=='__main__':
    out, phase = Path(sys.argv[1]), sys.argv[2]
    if phase in ('live','perf'):
        score_live(out, phase, '--inject' in sys.argv)
    if phase=='perf':
        score_passive(out)
