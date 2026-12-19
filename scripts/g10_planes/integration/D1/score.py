"""Score the full alternating campaign, keeping each rejection separate."""
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import median
import sys
from xml.etree import ElementTree


def read(path):
    return json.loads(path.read_bytes())


def check_native(folder):
    manifest = read(folder/'manifest.json')
    assert manifest['worker_joined'] and manifest['capture_complete']
    assert manifest['teardown_exit_codes'] == [0, 0, 0]
    root = read(folder/'preparation/root_teardown.json')
    assert root['worker_stopped'] and root['resources'] == {}


def tests(path):
    return Counter((t.attrib['classname'], t.attrib['name'])
                   for t in ElementTree.parse(path).iter('testcase'))


def metrics(out, record):
    for run in range(6):
        for code in ('I', 'U', 'X'):
            folder = out/f'native-{run}-{code}/native5/native'
            check_native(folder)
            for name in ('whd', 'hwd'):
                plan = read(folder/f'preparation/{name}-plan.json')
                assert plan['orientation'] == name and plan['certificate']
                trace = read(folder/f'preparation/{name}-trace.json')
                workload = Counter(row[0] for row in trace)
                record(run, code, 'prepare/'+name, int(plan['elapsed_s']*1e9), 30,
                       [name, plan['settled'], workload['candidate_scheduled'], workload['work_granted']])

        for mode, codes in [('upright', ('GG', 'U', 'X')), ('four', ('T', 'X'))]:
            for code in codes:
                path = out/f'{mode}-{run}-{code}/catalog.jsonl'
                rows = list(map(json.loads, path.read_text().splitlines()))
                assert [r['case'] for r in rows] == ['P3-A', 'P3-B', 'P1-A', 'P1-B']
                for row in rows:
                    case = row['case']
                    work = [row['mask'], row['directed']]
                    if mode == 'upright':
                        record(run, code, 'upright/'+case, row['upright_ns'], 10, work)
                    if code != 'U':
                        record(run, code, 'catalog/'+mode+'/'+case, row['ready_ns'], 10, work)

        for code in ('T', 'X'):
            folder = out/f'rpc-{run}-{code}/run/native'
            check_native(folder)
            pre = folder/'preparation'
            effects = list(csv.DictReader((pre/'side_effects.csv').open()))
            assert {r['kind'] for r in effects} == {'execution', 'registration', 'vacuum', 'map_commit'}
            assert all(r['actual'] == '0' and r['offline_sentinel'] == '1' for r in effects)
            rows = list(map(json.loads, (pre/'cases.jsonl').read_text().splitlines()))
            assert len(rows) == (17 if code == 'X' else 16)
            for row in rows:
                label = row['label']
                work = [row['pose'], row['heading'], row['diagnostic']]
                if label == 'automatic':
                    key = row['request_id']
                    work = [row['pose'], row['window_key'], row['diagnostic'], row['items'],
                            row['attempted_targets'],
                            [[d['heading'], d['available'], d['attempted']] for d in row['directions']]]
                    record(run, code, key+'/catalog', row['catalog_ns'], 10, work)
                    record(run, code, key+'/overall', row['total_ns'], 30, work)
                    # T freezes the side catalog after its solver timestamp.
                    elapsed = row['solver_ns']
                    if code == 'X':
                        assert elapsed <= 30e9
                        elapsed -= row['manual_catalog_ns']
                    record(run, code, key+'/solver', elapsed, 30, work)
                else:
                    key = label
                    metric = 'solver_ns' if row['solver_ns'] is not None else 'rpc_ns'
                    record(run, code, key+'/'+metric, row[metric], 30, work)
                    if row.get('lookup_ns') is not None:
                        record(run, code, key+'/lookup', row['lookup_ns'], .250, work)
                if row.get('recheck_ns') is not None:
                    record(run, code, key+'/recheck', row['recheck_ns'], 2, work)


def main(out, evidence):
    before, now = [tests(folder/'suite/junit.xml') for folder in (evidence, out)]
    assert sum(before.values()) == 950 and not before-now
    (out/'extra-tests.json').write_text(json.dumps(list((now-before).elements()), indent=2))
    check_native(out/'native5/native')
    for path in out.rglob('*.xml'):
        for suite in ElementTree.parse(path).iter('testsuite'):
            assert all(int(suite.get(k, 0)) == 0 for k in ('skipped', 'errors', 'failures')), path

    groups = defaultdict(lambda: defaultdict(dict))
    with (out/'cases.jsonl').open('w') as log:
        def record(run, code, group, ns, limit, work):
            assert ns > 0 and run not in groups[group][code]
            ok = ns <= limit*1e9
            print(json.dumps(dict(run=run, code=code, group=group, ns=ns, work=work,
                                  limit_s=limit, within_limit=ok)), file=log)
            groups[group][code][run] = (ns, work, ok)
        metrics(out, record)
    failed = []
    with (out/'timing.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['group', 'code', 'min_ns', 'median_ns', 'max_ns', 'candidate_ratio',
                         'match', 'within_limit', 'verdict'])
        for group, entries in sorted(groups.items()):
            assert ('T' in entries or 'I' in entries or 'GG' in entries or group == 'reused/solver_ns')
            candidate = entries['X']
            times = [candidate[i][0] for i in range(1, 6)]
            for code, series in entries.items():
                values = [series[i][0] for i in range(1, 6)]
                match = all(series[i][1] == candidate[i][1] == candidate[0][1] for i in range(1, 6))
                ratio = median(times)/median(values)
                absolute = all(series[i][2] for i in range(1, 6))
                verdict = 'not_evaluated' if not match else 'pass'
                if ratio > 1.10 or (code == 'X' and not absolute):
                    verdict = 'fail'
                writer.writerow([group, code, min(values), median(values), max(values), ratio,
                                 match, absolute, verdict])
                if verdict != 'pass':
                    failed.append((group, code, verdict))
    print('groups', len(groups), 'nonpassing', failed, flush=True)
    assert not failed


if __name__ == '__main__':
    main(*map(Path, sys.argv[1:]))
