"""Bind G7 report artifacts; raw capture identities remain in their original manifests."""
import hashlib
from pathlib import Path

root = Path(__file__).resolve().parents[1]
files = {root/'REPORT.md', root/'progress.json',
         root/'contract_g7/dispatch_bundle.json',
         root/'contract_g7/reviews_live_release.json'}
comparison = root/'comparison'
files.update(comparison.glob('*.py'))
files.update(p for p in comparison.glob('g7_*') if p.is_file())
for directory in comparison.glob('g7_*_layout'):
    files.update(p for p in directory.iterdir() if p.is_file())
evaluation = root/'evaluation_g7'
for name in ('offline_audit.json', 'post_verify.log', 'capacity_report.log',
             'rehearsal/summary.json', 'main_owner/result.json', 'capacity_owner/result.json'):
    files.add(evaluation/name)
for name in ('audits', 'capacity_report'):
    files.update(p for p in (evaluation/name).rglob('*') if p.is_file())
for case in ('coverage1', 'original3', 'seed0', 'seed1', 'seed2'):
    for name in ('manifest.json', 'driver/manifest.json', 'lidar_evidence.json',
                 'reference/summary.json', 'failure_window.json'):
        path = evaluation/case/name
        if path.exists():
            files.add(path)
with (root/'closure_manifest_g7.sha256').open('x') as output:
    for path in sorted(files):
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024*1024), b''):
                digest.update(chunk)
        output.write(f'{digest.hexdigest()}  {path.relative_to(root)}\n')
print(f'Bound {len(files)} final report artifacts; raw bags/CDR use original manifest identities.')
