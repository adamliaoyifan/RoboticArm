"""One full-corpus seed-state comparison after all timed pairs finish."""
from pathlib import Path
import datetime
import hashlib
import json
import os
import resource
import signal
import subprocess
import time

ROOT = Path('/home/adamliao/work/elfin_humble_ws')
OUT = Path(__file__).resolve().parent
BINARY = Path('/tmp/elfin-scene-cache-corpus-20261127-build-current/snapshot_scene_cache_corpus')
WRAPPER = '/tmp/elfin-compact-capacity-20261126/scripts/production/run.sh'
MANIFEST = OUT / 'corpus_collision_parity_manifest.json'
ROWS = OUT / 'corpus_collision_parity.jsonl'
LOG = OUT / 'corpus_collision_parity.log'
RESOURCE_LOG = OUT / 'corpus_collision_parity_resource.log'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stamp():
    return datetime.datetime.now().astimezone().isoformat()


def save(manifest):
    temporary = MANIFEST.with_suffix('.tmp')
    temporary.write_text(json.dumps(manifest, indent=2) + '\n')
    temporary.replace(MANIFEST)


def limits():
    resource.setrlimit(resource.RLIMIT_AS, (2 * 1024**3, 2 * 1024**3))


assert json.loads((OUT / 'benchmark_manifest.json').read_text())['capture_complete']
assert not MANIFEST.exists() and not ROWS.exists(), 'never overwrite an attempted corpus run'
corpus = [json.loads(line) for line in (OUT / 'corpus.jsonl').read_text().splitlines()]
assert len(corpus) == 14459
build_identity = json.loads((OUT / 'corpus_build_identity.json').read_text())
assert sha(BINARY) == build_identity['binary_sha256']
for path, digest in build_identity['files'].items():
    if path.endswith('.cpp') or path.endswith('.hpp'):
        assert sha(ROOT / path) == digest, path
command = [WRAPPER, '/usr/bin/time', '-v', '-o', str(RESOURCE_LOG),
           'taskset', '-c', '30', str(BINARY), str(OUT / 'requests.txt'),
           '--ros-args', '--params-file', str(OUT / 'model_parameters.yaml')]
manifest = dict(started_at=stamp(), capture_complete=False, pass_gate=False,
    required_count=14459, command=command, binary_sha256=sha(BINARY),
    source_revision=subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', '2ab1b883'], text=True).strip(),
    inspected_worktree_revision=subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip(),
    source_sha256=sha(ROOT / 'src/luggage_planning/test/snapshot_scene_cache_corpus.cpp'),
    build_identity_sha256=sha(OUT / 'corpus_build_identity.json'),
    product_source_identity_sha256=sha(OUT / 'product_source_identity.json'),
    requests_sha256=sha(OUT / 'requests.txt'), corpus_sha256=sha(OUT / 'corpus.jsonl'),
    model_parameters_sha256=sha(OUT / 'model_parameters.yaml'),
    environment=dict(ROS_DOMAIN_ID='187', ROS_LOCALHOST_ONLY='1', LC_ALL='C'),
    cpu_affinity=[30], wall_cap_s=1800, process_address_space_cap_bytes=2 * 1024**3,
    rss_cap_bytes=512 * 1024**2,
    scope='Every original request seed; full original scene ACM; no IK search. This does not cover all possible joint states.')
save(manifest)
began = time.monotonic()
with ROWS.open('wb') as rows, LOG.open('wb') as log:
    child = subprocess.Popen(command, stdout=rows, stderr=log, start_new_session=True,
        env=dict(os.environ, ROS_DOMAIN_ID='187', ROS_LOCALHOST_ONLY='1', LC_ALL='C'), preexec_fn=limits)
    manifest['pid'] = child.pid
    save(manifest)
    try:
        manifest['returncode'] = child.wait(timeout=1800)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGTERM)
        try:
            child.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()
        manifest.update(returncode=child.returncode, failure='WALL_CAP')
    rows.flush()
    os.fsync(rows.fileno())
    log.flush()
    os.fsync(log.fileno())
manifest.update(completed_at=stamp(), elapsed_wall_s=time.monotonic() - began,
                rows_sha256=sha(ROWS), log_sha256=sha(LOG),
                resource_log_sha256=sha(RESOURCE_LOG))
for line in RESOURCE_LOG.read_text().splitlines():
    if 'Maximum resident set size (kbytes):' in line:
        manifest['rss_peak_bytes'] = int(line.rsplit(':', 1)[1]) * 1024
save(manifest)
parsed = [json.loads(line) for line in ROWS.read_text().splitlines()]
manifest['count'] = len(parsed)
save(manifest)
assert manifest['returncode'] == 0 and len(parsed) == len(corpus)
for index, (row, source) in enumerate(zip(parsed, corpus)):
    assert row['index'] == index and row['request_id'] == source['request_id']
    assert row['request_sha256'] == source['request_sha256']
    assert row['scene_sha256'] == source['scene_sha256']
    assert type(row['fresh_collision']) is bool and type(row['cached_collision']) is bool
manifest.update(mismatches=sum(row['fresh_collision'] != row['cached_collision'] for row in parsed),
                collision_count=sum(row['fresh_collision'] for row in parsed),
                clear_count=sum(not row['fresh_collision'] for row in parsed),
                cache_hits=sum(row['cache_hit'] for row in parsed), capture_complete=True)
manifest['outcome_class_coverage'] = {
    'collision': 'evaluated' if manifest['collision_count'] else 'not_evaluated',
    'clear': 'evaluated' if manifest['clear_count'] else 'not_evaluated'}
manifest['pass_gate'] = (manifest['mismatches'] == 0 and
                         manifest['rss_peak_bytes'] <= manifest['rss_cap_bytes'])
save(manifest)
assert manifest['pass_gate'], manifest
print(json.dumps(manifest, indent=2))
