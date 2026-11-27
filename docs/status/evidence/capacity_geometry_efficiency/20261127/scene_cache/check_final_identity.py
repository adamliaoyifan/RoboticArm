"""Check immutable replay artifacts and runtime bytes after the completed runs."""
from pathlib import Path
import datetime
import hashlib
import json
import subprocess

ROOT = Path('/home/adamliao/work/elfin_humble_ws')
OUT = Path(__file__).resolve().parent


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def load(name):
    return json.loads((OUT / name).read_text())


checks = []


def check(label, actual, expected):
    checks.append(dict(label=label, actual=actual, expected=expected,
                       passed=actual == expected))


product = load('product_source_identity.json')
source = load('source_identity.json')
build = load('corpus_build_identity.json')
benchmark = load('benchmark_manifest.json')
parity = load('corpus_collision_parity_manifest.json')
controls = load('functional_controls_summary.json')
for name, manifest in [('benchmark', benchmark), ('collision', parity), ('controls', controls)]:
    check(name + ':complete', manifest['capture_complete'], True)
    check(name + ':gate', manifest['pass_gate'], True)
for path, digest in product['files'].items():
    check('runtime:' + path, sha(ROOT / path), digest)
prefix = (ROOT / 'src/luggage_planning/CMakeLists.txt').read_bytes().split(b'if(BUILD_TESTING)', 1)[0]
check('cmake_product_prefix', hashlib.sha256(prefix).hexdigest(),
      product['cmake_product_prefix_sha256'])
for path, digest in source['files'].items():
    committed = subprocess.check_output(['git', '-C', str(ROOT), 'show',
                                        source['implementation_revision'] + ':' + path])
    check('compiled_revision:' + path, hashlib.sha256(committed).hexdigest(), digest)
    if path.endswith('.cpp') or path.endswith('.hpp'):
        check('current_replay_source:' + path, sha(ROOT / path), digest)
for path, digest in build['files'].items():
    check('corpus_source:' + path, sha(ROOT / path), digest)
for mode, binary in benchmark['binaries'].items():
    check('frozen_binary:' + mode, sha(binary['path']), binary['sha256'])
for run in benchmark['runs']:
    check('benchmark_rows:' + run['rows'], sha(OUT / run['rows']), run['sha256'])
check('baseline_header', sha('/tmp/elfin-scene-cache-20261127-baseline/luggage_planning/snapshot_tool_ik.hpp'),
      source['baseline_snapshot_header_sha256'])
check('frozen_binary:collision', sha(build['binary_path']), build['binary_sha256'])
check('controls_binary', controls['binary_sha256'], benchmark['binaries']['new']['sha256'])
check('native_fixture_binary', sha('/tmp/elfin-scene-cache-20261127-build/test_snapshot_scene_cache'),
      controls['native_fixture_binary_sha256'])
for name, field in [('corpus.jsonl', 'corpus_sha256'), ('requests.txt', 'requests_sha256'),
                    ('model_parameters.yaml', 'model_parameters_sha256')]:
    digest = sha(OUT / name)
    check('benchmark_input:' + name, digest, benchmark[field])
    check('collision_input:' + name, digest, parity[field])
for name, field in [('corpus_collision_parity.jsonl', 'rows_sha256'),
                    ('corpus_collision_parity.log', 'log_sha256'),
                    ('corpus_collision_parity_resource.log', 'resource_log_sha256'),
                    ('corpus_build_identity.json', 'build_identity_sha256'),
                    ('product_source_identity.json', 'product_source_identity_sha256')]:
    check('collision_artifact:' + name, sha(OUT / name), parity[field])
for name, field in [('native_controls.log', 'native_controls_sha256'),
                    ('service_controls_final.jsonl', 'service_controls_sha256'),
                    ('source_identity.json', 'source_identity_sha256'),
                    ('model_parameters.yaml', 'model_parameters_sha256'),
                    ('product_source_identity.json', 'product_source_identity_sha256')]:
    check('control_artifact:' + name, sha(OUT / name), controls[field])
frozen_diff = subprocess.check_output(['git', '-C', '/tmp/elfin-compact-capacity-20261126',
                                      'diff', '--name-only', '--', 'src/luggage_planning'], text=True)
check('frozen_G7_tracked_planning_source_diff', frozen_diff, '')
result = dict(schema='snapshot-ik-final-identity-v1',
              checked_at=datetime.datetime.now().astimezone().isoformat(),
              inspected_worktree_revision=subprocess.check_output(
                  ['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip(),
              scope='Identity and completion checks; the separate engineering audit recomputes every raw-row gate.',
              checks=checks, pass_gate=all(row['passed'] for row in checks))
(OUT / 'final_identity_check.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps(dict(pass_gate=result['pass_gate'], checks=len(checks),
                     failed=[row['label'] for row in checks if not row['passed']])))
assert result['pass_gate']
