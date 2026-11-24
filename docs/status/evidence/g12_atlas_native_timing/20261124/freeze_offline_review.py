"""Bind existing offline artifacts; grant neither solver calls nor live work."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


ROOT = Path('/home/adamliao/work/elfin_humble_ws')
WORKSPACE = Path('/home/adamliao/.cache/elfin-g12-atlas-binding')
BASE = Path(__file__).resolve().parent
PRIOR = ROOT / 'docs/status/evidence/g12_atlas_binding_repair/20261124'
STATIC = ROOT / 'docs/status/evidence/g12_static_sync_repair/20261124'
PRODUCT = '9281eb37c0e8f174335b98dd421f5f85bd30dbeb'


def digest(path):
    hasher = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            hasher.update(chunk)
    return hasher.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan-revision', required=True)
    args = parser.parse_args()
    subprocess.run(['git', '-C', str(ROOT), 'cat-file', '-e',
                    args.plan_revision + ':docs/status/evidence/g12_atlas_native_timing/20261124/REVIEW_PLAN.md'], check=True)
    assert subprocess.check_output(['git', '-C', str(WORKSPACE), 'rev-parse', 'HEAD'], text=True).strip() == PRODUCT
    assert subprocess.check_output(['git', '-C', str(ROOT), 'show',
                                    args.plan_revision + ':docs/status/evidence/g12_atlas_native_timing/20261124/REVIEW_PLAN.md']) == (BASE / 'REVIEW_PLAN.md').read_bytes()
    protected = {}

    def add(path, expected=None):
        path = path.absolute()
        actual = digest(path)
        if expected is not None:
            assert actual == expected, str(path)
        protected[str(path)] = actual

    build = json.loads((BASE / 'build01/manifest.json').read_text())
    assert build['passed'] and build['revision'] == PRODUCT and not build['concurrent_changes']
    for relative, expected in build['source_after'].items():
        add(WORKSPACE / relative, expected)
    for path in sorted((WORKSPACE / 'install-production').rglob('*')):
        if path.is_file() and '__pycache__' not in path.parts and path.suffix not in ('.pyc', '.pyo'):
            add(path)
    excluded = {'offline_review_bundle.json', 'manifest.sha256', 'artifact_index.json'}
    for folder in (PRIOR, BASE):
        for path in sorted(folder.rglob('*')):
            if (path.is_file() and '__pycache__' not in path.parts and 'claude_review' not in path.parts
                    and path.suffix not in ('.pyc', '.pyo') and path.name not in excluded):
                add(path)
    add(STATIC / 'identity_gate.py')
    runtime = STATIC / 'claude_eval/coverage1/runtime'
    for name in ('robot.urdf', 'robot.srdf', 'launch.json', 'prepare/boundaries.jsonl'):
        add(runtime / name)
    rows = [json.loads(line) for line in (runtime / 'prepare/boundaries.jsonl').read_text().splitlines()]
    for row in rows:
        if row['boundary'] in ('aperture_ik_request', 'aperture_ik_response', 'local_request', 'local_response'):
            add(runtime / 'prepare' / row['file'], row['stored_sha256'])
    launch = json.loads((runtime / 'launch.json').read_text())
    add(Path(launch['resolved']['scene_tf_config']))
    qualification = json.loads((WORKSPACE / 'src/luggage_planning/data/reachability_atlas_deploy_update_gazebo/operation_atlas_qualification_v2.json').read_text())
    old_prefix = Path('/home/adamliao/.cache/elfin-g12-static-sync/install-production')
    for resource in qualification['atlas_model_identity']['resources']:
        add(old_prefix / resource['package'] / 'share' / resource['package'] / resource['path'], resource['sha256'])
    add(ROOT / 'docs/agents/eng/2026-11-24_2040_g12-native-carry-closure.md')
    add(STATIC / 'claude_eval/REPORT.md', '1c93aa7ab051cf8037cb93f4d15dc4036dffe3381c811a016f2e0cfad909c4ec')
    add(STATIC / 'claude_eval/ANALYSIS_candidate_selection.md', '9fc5cf28f77b4f4853bd78c1c21129c6fe2d04c65a5fe148a2588386d784cd31')
    release = BASE / 'LIVE_NOT_AUTHORIZED.json'
    assert not release.exists()
    total_bytes = sum(Path(path).stat().st_size for path in protected)
    assert len(protected) <= 20000 and total_bytes < 2 * 1024**3
    bundle = dict(schema='g12-atlas-offline-review-v1', workspace=str(WORKSPACE),
                  product_revision=PRODUCT, plan_revision=args.plan_revision,
                  protected_files=protected, protected_count=len(protected),
                  protected_bytes=total_bytes, reviews_live_release=str(release),
                  output_directory=str(BASE / 'claude_review'),
                  native_rpc_allowed=0, scored_units_allowed=0, live_authorized=False,
                  resources=dict(wall_s=1800, memory_bytes=4*1024**3,
                                 read_and_decompress_bytes=12*1024**3, output_bytes=64*1024**2))
    with (BASE / 'offline_review_bundle.json').open('x') as stream:
        json.dump(bundle, stream, indent=2, sort_keys=True)
    print(json.dumps({key: value for key, value in bundle.items() if key != 'protected_files'}))


if __name__ == '__main__':
    main()
