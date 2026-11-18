"""Read-only review of archived gen3 inputs; does not launch ROS or Gazebo."""
from collections import defaultdict
from datetime import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile

ROOT = Path(__file__).resolve().parents[6]
OUT = Path(__file__).resolve().parent
RUN = OUT.parent / 'attempt03' / 'three_box_start01'


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


result = {
    'reviewed_at': datetime.now().astimezone().isoformat(),
    'head': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
    'scope': 'read-only archived evidence/source review; no runtime or fault injection',
    'input_sha256': {},
    'runtime_source_identity': {},
}
paths = [
    'src/luggage_gazebo/luggage_gazebo/rigid_attachment.py',
    'src/luggage_gazebo/scripts/pickup_box_spawner_node.py',
    'src/luggage_planning/scripts/vacuum_controller_node.py',
    'src/luggage_planning/luggage_planning/attachment/observer_payload_mask.py',
    'src/luggage_planning/luggage_planning/attachment/vacuum_backend.py',
    'src/luggage_planning/luggage_planning/attachment/attachment_frame_adapters.py',
    'src/luggage_planning/luggage_planning/joint_operation/attachment.py',
    'src/luggage_planning/luggage_planning/joint_operation/runtime.py',
]
with tarfile.open(RUN / 'runtime_sources.tar.gz') as archive:
    names = archive.getnames()
    for path in paths:
        matching = [name for name in names if name == path or name.endswith('/' + path)]
        if len(matching) != 1:
            raise ValueError(('archive identity unavailable', path, matching))
        archived = archive.extractfile(matching[0]).read()
        current = (ROOT / path).read_bytes()
        result['runtime_source_identity'][path] = dict(
            archived_sha256=digest(archived), current_sha256=digest(current),
            equal=archived == current)
        if path.endswith('/rigid_attachment.py'):
            historical = subprocess.check_output(['git', 'show', '6e91741a:' + path], cwd=ROOT)
            result['rigid_6e91741a_identity'] = dict(
                historical_sha256=digest(historical), equal=historical == archived == current)

driver = json.loads((RUN / 'driver/manifest.json').read_text())
runner = json.loads((RUN / 'manifest.json').read_text())
result['observed_verdict'] = dict(
    driver_reason=driver['reason'], completed_boxes=driver['completed_boxes'],
    driver_capture_complete=driver['capture_complete'],
    driver_capture_errors=driver['latest_boundary_capture_errors'],
    runner_capture_complete=runner['capture_complete'], runner_missing=runner['missing'],
    residuals_after=runner['residuals_after'], profile_sha256=runner['profile_sha256'])
execution = next(row for row in driver['stages'] if row['stage'] == 'box2_execute')
end = execution['begin'] + execution['elapsed_s']
result['rings'] = {}
for name in ['observer_box2', 'observer_failure']:
    folder = RUN / 'driver' / name
    rows = [json.loads(line) for line in (folder / 'index.jsonl').read_text().splitlines()]
    summary = json.loads((folder / 'summary.json').read_text())
    result['rings'][name] = dict(
        summary=summary, index_records=len(rows),
        indexed_span_s=max(row['monotonic'] for row in rows) - min(row['monotonic'] for row in rows),
        stored_mb=summary['stored_bytes'] / 1e6,
        stored_mib=summary['stored_bytes'] / 2**20)
    if name == 'observer_box2':
        topics = defaultdict(list)
        for row in rows:
            if end - 3 <= row['monotonic'] <= end:
                topics[row['topic']].append(row['monotonic'])
        result['execute_tail_proxy'] = dict(
            note='Last 3s of box2 execute ledger; NOT a measured RPC request/response window',
            begin=end - 3, end=end,
            topics={topic: dict(count=len(stamps), max_gap_s=max(
                (b-a for a, b in zip(stamps, stamps[1:])), default=None))
                for topic, stamps in sorted(topics.items())})
    for filename in ['summary.json', 'index.jsonl']:
        path = folder / filename
        result['input_sha256'][str(path.relative_to(ROOT))] = digest(path.read_bytes())

for path in [RUN / 'manifest.json', RUN / 'driver/manifest.json', RUN / 'launch.log', RUN / 'driver.log']:
    result['input_sha256'][str(path.relative_to(ROOT))] = digest(path.read_bytes())

result['installed_package_versions'] = subprocess.check_output(
    ['dpkg-query', '-W', 'libignition-gazebo6', 'libignition-gazebo6-plugins'], text=True)
upstream_review = OUT / 'upstream_review.json'
result['upstream_review'] = json.loads(upstream_review.read_text())
result['input_sha256'][str(upstream_review.relative_to(ROOT))] = digest(upstream_review.read_bytes())
result['upstream_limit'] = 'Release-tag source reviewed through browser; local download failed; no binary/source equivalence claim'
(OUT / 'verification.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
print(json.dumps(dict(
    runtime_files=len(paths), all_runtime_equal=all(x['equal'] for x in result['runtime_source_identity'].values()),
    rigid_historical_equal=result['rigid_6e91741a_identity']['equal'],
    driver_capture_complete=driver['capture_complete'], runner_capture_complete=runner['capture_complete'])))
