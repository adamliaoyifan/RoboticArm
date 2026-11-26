"""Read-only measured admission for the already frozen capacity workload."""
import hashlib
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GIB = 2**30


def size(path):
    return sum(p.stat().st_size for p in path.rglob('*') if p.is_file())


rows = []
for name, count in [('coverage1', 1), ('original3', 3)]:
    run = ROOT / 'evaluation' / name
    manifest = json.loads((run / 'manifest.json').read_text())
    driver = json.loads((run / 'driver/manifest.json').read_text())
    timing_path = ROOT / 'evaluation/audits' / name / 'timing.json'
    timing = json.loads(timing_path.read_text())
    assert manifest['capture_complete'] and not manifest['missing']
    assert len(driver['completed_boxes']) == count
    assert timing['coverage'] == 'complete'
    total, sensor = size(run), size(run / 'sensor_window')
    rows.append(dict(case=name, boxes=count, bytes=total, snapshot_bytes=sensor,
                     other_bytes_per_box=(total-sensor)/count,
                     snapshot_bound=manifest['sensor_snapshot_budget']['retained_payload_bytes_max'],
                     peak_sum_process_rss_bytes=max(sum(p['rss_bytes'] for p in r['processes'])
                                                   for r in timing['resources']),
                     timing_sha256=hashlib.sha256(timing_path.read_bytes()).hexdigest()))

# Snapshot count is bounded per run (8), not per box: simulation.py records
# entry views, preflight, one failure and final flush. Add the entire observed
# snapshot size as extra overhead allowance beyond its 16 GiB payload bound.
# All other observed bytes scale with boxes; ALSO reserve full metrics/reference
# and provenance ceilings. This intentionally double-counts their observed part.
parts = dict(snapshot_payload=max(r['snapshot_bound'] for r in rows),
             snapshot_extra_allowance=max(r['snapshot_bytes'] for r in rows),
             measured_other_30_boxes=30*max(r['other_bytes_per_box'] for r in rows),
             metrics_full_ceiling=32*GIB, reference_full_ceiling=1.25*GIB,
             floor_provenance_full_ceiling=.5*GIB)
projection = sum(parts.values())
memory = dict(line.split(':', 1) for line in Path('/proc/meminfo').read_text().splitlines())
available = int(memory['MemAvailable'].split()[0])*1024
free = shutil.disk_usage(ROOT).free
result = dict(cases=rows, projection_components=parts, projected_30_box_bytes=projection,
              free_bytes=free, memory_available_bytes=available,
              passed=projection<=128*GIB and free>=148*GIB and available>=20*GIB,
              limits='Estimate, not an upper bound on candidate complexity. Monitor actual case/campaign bytes; stop through owner at frozen limits.',
              memory_semantics='sum RSS includes shared mappings; not unique physical RAM',
              child_ceilings={'prepare_request_MiB':256, 'driver_per_box_MiB':256,
                              'execution_journal_MiB':128, 'metrics_GiB':32,
                              'reference_GiB':1.25, 'floor_provenance_GiB':.5})
(ROOT/'engineering/capacity_resource_admission.json').write_text(json.dumps(result, indent=2)+'\n')
print(json.dumps(dict(passed=result['passed'], projection_GiB=projection/GIB,
                     free_GiB=free/GIB, memory_available_GiB=available/GIB,
                     peak_sum_RSS_GiB=[r['peak_sum_process_rss_bytes']/GIB for r in rows])))
raise SystemExit(0 if result['passed'] else 1)
