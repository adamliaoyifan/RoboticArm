"""Read-only engineering gate, then immutable dispatch binding; never live release.

Before freeze: --workspace WORK --output engineering_gate.json
After freeze:  --bundle dispatch_bundle.json --gate engineering_gate.json
               --output offline_audit.json
Every output is exclusive. Missing evidence is a failed gate, not an exemption.
"""
import argparse
from collections import Counter
import gzip
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import subprocess
import sys
import xml.etree.ElementTree as ET

REQUIRED_CHECKS = ('isolated_build', 'installed_artifact', 'installed_tests',
                   'layout_replay', 'geometry_prefilter', 'scene_cache_performance',
                   'scene_cache_collision_controls')
SCOPE = dict(spatial_geometry_update='not_evaluated',
             temporal_evidence='installed regression only; no static bound reduction',
             layout='nine independent original maps; no stitched prefix or capacity claim',
             performance='five paired offline runs on the recorded machine and corpus',
             live_authorization=False, physical_capacity='not_evaluated')
CHECK_SCOPES = dict(
    isolated_build='Clean isolated revision, unchanged build source and completed production build.',
    installed_artifact='Installed path and byte provenance plus package/resource checks; no live qualification.',
    installed_tests='Exact collected/executed test identities and all observed product imports from isolated install.',
    layout_replay='Nine independent G7 maps, 84 reconstructed scores and all 18 archived incumbent vectors.',
    geometry_prefilter='128 indexed memberships / 127 unique native requests; 107 release negatives and 19 positive memberships / 18 unique positives.',
    scene_cache_performance='Five alternating pairs, 14459 identical request bytes per run, recomputed timing/resource gates.',
    scene_cache_collision_controls='14459 fixed-seed collision comparisons plus 530 synthetic comparisons and 10 service controls.')
SCORE_FIELDS = ('upper_layer', 'support_height_m', 'depth_region', 'hull_boundary_voxels',
                'negative_remaining_rectangle_cells', 'negative_opening_area_cells', 'fragments',
                'neighbor_gap_m', 'negative_alignment_m', 'wall_gap_m', 'layout_expansion_m2',
                'motion_duration_ns', 'candidate_id')
PRODUCT_PACKAGES = {'luggage_planning', 'luggage_mapping', 'luggage_packing',
                    'luggage_perception', 'luggage_description', 'luggage_gazebo'}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def file_sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(chunk)
    return value.hexdigest()


def finite(value, name):
    require(type(value) in (int, float) and math.isfinite(value) and value >= 0,
            'INVALID_NONNEGATIVE_NUMBER:' + name)
    return value


def same_number(actual, recorded, name):
    require(math.isclose(actual, recorded, rel_tol=1e-10, abs_tol=1e-12),
            'RECOMPUTED_METRIC_DIFFERS:' + name)


class Inputs:
    """Actual consumed bytes, including dependencies, become freeze inputs."""
    def __init__(self):
        self.hashes = {}
        self.historical_hashes = {}
        self.historical_sizes = {}

    def remember(self, path, value):
        path = str(Path(path).absolute())
        require(path not in self.hashes or self.hashes[path] == value, 'INPUT_CHANGED_DURING_AUDIT:' + path)
        self.hashes[path] = value
        return value

    def verify(self, path, expected=None):
        value = self.remember(path, file_sha(path))
        require(expected is None or value == expected, 'INPUT_SHA_MISMATCH:' + str(path))
        return value

    def raw(self, path):
        data = Path(path).read_bytes()
        self.remember(path, digest(data))
        return data

    def json(self, path):
        return json.loads(self.raw(path))

    def rows(self, path):
        return [json.loads(line) for line in self.raw(path).splitlines() if line.strip()]

    def historical(self, path, *, stored_sha=None, raw_sha=None):
        # These closed baseline bytes are consumed once for qualification.
        # Their identity record is sealed by the gate SHA; live never rereads
        # them. A later historical replay must verify them afresh.
        path = str(Path(path).absolute())
        packed = Path(path).read_bytes()
        actual = digest(packed)
        require(path not in self.historical_hashes or self.historical_hashes[path] == actual,
                'HISTORICAL_INPUT_CHANGED_DURING_AUDIT:' + path)
        self.historical_hashes[path] = actual
        self.historical_sizes[path] = len(packed)
        require(stored_sha is None or actual == stored_sha, 'HISTORICAL_STORED_SHA_MISMATCH:' + path)
        if raw_sha is not None:
            require(digest(gzip.decompress(packed)) == raw_sha, 'HISTORICAL_RAW_SHA_MISMATCH:' + path)


def workspace_identity(workspace):
    revision = subprocess.check_output(['git', '-C', str(workspace), 'rev-parse', 'HEAD'], text=True).strip()
    dirty = subprocess.check_output(['git', '-C', str(workspace), 'status', '--porcelain'], text=True).strip()
    require(not dirty, 'ISOLATED_WORKSPACE_DIRTY')
    return revision


def build_check(inputs, base, workspace, revision):
    receipt = inputs.json(base / 'engineering/build02/manifest.json')
    require(receipt['stage'] == 'production_build' and receipt['revision'] == revision, 'BUILD_REVISION')
    require(receipt['exit_code'] == 0 and receipt['passed'] is True and
            receipt['capture_complete'] is True and receipt['replay_possible'] is True, 'BUILD_INCOMPLETE')
    require(not receipt['dirty'] and not receipt['concurrent_changes'] and
            receipt['source_before'] == receipt['source_after'] and receipt['source_after'], 'BUILD_SOURCE_CHANGED')
    command = receipt['command']
    require('-DAMENT_CMAKE_SYMLINK_INSTALL=OFF' in command and '-DBUILD_TESTING=OFF' in command, 'BUILD_PREFIX_POLICY')
    require(receipt['installed_python_syntax']['passed'] is True and
            not receipt['installed_python_syntax']['errors'], 'INSTALLED_SYNTAX')
    for name, expected in receipt['source_after'].items():
        require(not Path(name).is_absolute() and '..' not in Path(name).parts, 'BUILD_SOURCE_PATH')
        inputs.verify(workspace / name, expected)
    return dict(source_files=len(receipt['source_after']), revision=revision)


def install_check(inputs, base, workspace):
    record = inputs.json(base / 'engineering/install02.json')
    prefix = workspace / 'install-production'
    require(Path(record['prefix']).resolve() == prefix.resolve(), 'INSTALL_PREFIX')
    checks = record['checks']
    require(record['passed'] is True and checks and all(row['passed'] is True for row in checks), 'INSTALL_CHECKS_FAILED')
    # Recheck concrete bytes/paths, not only the aggregate boolean.
    count = 0
    for row in checks:
        if 'path' in row:
            path = Path(row['path']).resolve()
            require(path.is_relative_to(prefix.resolve()), 'INSTALL_PATH_ESCAPE:' + str(path))
            if path.is_file():
                inputs.verify(path, row.get('sha256'))
                count += 1
        if row.get('kind') == 'resource':
            package, relative = row['name'].split('/', 1)
            installed = prefix / package / 'share' / package / relative
            inputs.verify(installed, inputs.verify(workspace / 'src' / package / relative))
    require(count > 0 and any(row.get('kind') == 'ament_package' for row in checks), 'INSTALL_CHECKS_EMPTY')
    return dict(checks=len(checks), verified_paths=count, prefix=str(prefix))


def check_test_identities(collected, xml_bytes):
    require(collected and len(collected) == len(set(collected)), 'EMPTY_OR_DUPLICATE_COLLECTION')
    tree = ET.fromstring(xml_bytes)
    cases = list(tree.iter('testcase'))
    require(cases and all(not any(case.find(tag) is not None for tag in ('failure','error','skipped'))
                         for case in cases), 'TEST_FAILURE_SKIP_OR_ERROR')
    for suite in tree.iter('testsuite'):
        require(all(int(suite.get(key, '0')) == 0 for key in ('failures', 'errors', 'skipped')), 'TEST_SUITE_FAILURE')
    expected = []
    for nodeid in collected:
        components = nodeid.split('::')
        require(len(components) >= 2 and components[0].endswith('.py'), 'COLLECTION_NODE_ID')
        classname = components[0][:-3].replace('/', '.')
        if len(components) > 2:
            classname += '.' + '.'.join(components[1:-1])
        expected.append((classname, components[-1]))
    actual = [(case.attrib['classname'], case.attrib['name']) for case in cases]
    require(Counter(expected) == Counter(actual), 'COLLECTED_EXECUTED_IDENTITY_MISMATCH')
    return len(cases)


def requested_test_is_collected(selector, collected):
    """Match pytest collectors and complete parameter IDs, never name prefixes."""
    for node in collected:
        if node == selector:
            return True
        # An explicitly selected parameter case requires that exact case.
        if '[' in selector.partition('::')[2]:
            continue
        if node.startswith(selector + '::'):
            return True
        # Selecting an unparameterized function collects its parameter cases.
        if '::' in selector and node.startswith(selector + '[') and node.endswith(']'):
            return True
    return False


def installed_test_check(inputs, base, workspace):
    root = base / 'engineering/installed02'
    collected = inputs.json(root / 'collected.json')
    executed = check_test_identities(collected, inputs.raw(root / 'tests.xml'))
    record = inputs.json(root / 'execution.json')
    command = inputs.json(root / 'command.json')
    require(record['exit_code'] == 0 and not record['noninstalled_product_imports'], 'INSTALLED_TEST_EXIT_OR_IMPORTS')
    modules = record['loaded_product_modules']
    require(modules and PRODUCT_PACKAGES <= {name.split('.')[0] for name in modules}, 'MISSING_INSTALLED_PRODUCT_MODULES')
    prefix = (workspace / 'install-production').resolve()
    verified_sources = 0
    for name, filename in modules.items():
        path = Path(filename).resolve()
        require(path.is_relative_to(prefix), 'NONISOLATED_PRODUCT_IMPORT:' + name)
        installed_sha = inputs.verify(path)
        source = workspace / 'src' / name.split('.')[0] / Path(*name.split('.'))
        source = source / '__init__.py' if path.name == '__init__.py' else source.with_suffix('.py')
        require(source.is_file(), 'PRODUCT_SOURCE_NOT_FOUND:' + name)
        inputs.verify(source, installed_sha)
        verified_sources += 1
    require('--noconftest' in command['pytest'], 'INSTALLED_TEST_CONFIGURATION')
    requested = [value for value in command['pytest'] if value.startswith(str(workspace) + '/') and '.py' in value]
    require(requested, 'INSTALLED_TEST_SCOPE_EMPTY')
    for value in requested:
        relative = value[len(str(workspace))+1:]
        require(requested_test_is_collected(relative, collected), 'REQUESTED_TEST_NOT_COLLECTED:' + relative)
    for filename in ('test_certified_layout_resolution.py', 'test_preparation_geometry_prefilter.py',
                     'test_joint_operation_target_geometry_prefilter.py', 'test_operation_runtime_maps.py',
                     'test_joint_operation_runtime.py', 'test_receipt_window.py'):
        require(any(value.endswith('/'+filename) for value in requested), 'REQUIRED_INSTALLED_TEST_SCOPE:' + filename)
    inputs.verify(base / 'engineering/run_installed_checks.py')
    return dict(collected=len(collected), executed=executed, modules=len(modules),
                installed_source_matches=verified_sources)


def layout_numbers(record):
    require(record['status'] == 'pass' and record['missing_inputs'] == [], 'LAYOUT_INCOMPLETE')
    expected = {(case, box): (counts[box-1], events[box-1]) for case, counts, events in (
        ('original3', (14,6,12), (1,2,4)), ('seed0', (17,10,7), (1,4,2)), ('seed2', (12,4,2), (1,1,2))) for box in (1,2,3)}
    decisions = record['decisions']
    require(len(decisions) == 9 and {(d['case'], d['box_index']) for d in decisions} == set(expected), 'LAYOUT_DECISION_SET')
    fields = record['score_fields']
    require(tuple(fields) == SCORE_FIELDS, 'LAYOUT_SCORE_SCHEMA')
    total_scores = total_events = 0
    for decision in decisions:
        scores, parity = decision['certified_scores'], decision['old_incumbent_parity']
        require((len(scores), len(parity)) == expected[(decision['case'], decision['box_index'])], 'LAYOUT_SAMPLE_COUNT')
        require([row['certificate_index'] for row in scores] == list(range(len(scores))), 'LAYOUT_CERTIFICATE_IDENTITIES')
        require(decision['arrival_order_checks'] == 16, 'LAYOUT_ORDER_CONTROLS')
        for row in scores:
            require(len(row['score']) == 13 and row['candidate_id'] == row['score'][-1], 'LAYOUT_SCORE_ROW')
            timing = row['timing_binding']
            require(timing['candidate_id'] == row['candidate_id'] and timing['duration_ns'] == row['score'][-2], 'LAYOUT_TIMING_CID')
            require(timing['parameterization_trace_index'] < timing['timed_legs_trace_index'] < timing['plan_ready_trace_index']
                    and timing['branch_id'].startswith(row['candidate_id'] + ':pick:'), 'LAYOUT_TIMING_ORDER')
        for event in parity:
            require(set(event['fields']) == set(fields), 'LAYOUT_MISSING_PARITY_FIELD')
            score = scores[event['certificate_index']]['score']
            for index, name in enumerate(fields):
                values = event['fields'][name]
                require(values['recomputed'] == score[index], 'LAYOUT_PARITY_WRONG_CERTIFICATE')
                actual, archived = values['recomputed'], values['archived']
                if isinstance(actual, (str, bool)) or isinstance(archived, (str, bool)):
                    require(actual == archived, 'LAYOUT_PARITY_IDENTITY')
                else:
                    require(abs(actual-archived) <= 1e-12, 'LAYOUT_PARITY_NUMBER')
        require(decision['old_winner']['certificate_index'] == parity[-1]['certificate_index'], 'LAYOUT_OLD_WINNER')
        winner = decision['new_decision']['winner_certificate_index']
        require(decision['new_winner']['certificate_index'] == winner and
                scores[winner]['candidate_id'] == decision['new_decision']['winner'], 'LAYOUT_NEW_WINNER')
        total_scores += len(scores)
        total_events += len(parity)
    require(record['certified_scores'] == total_scores == 84 and record['archived_incumbents'] == total_events == 18, 'LAYOUT_TOTALS')
    return dict(decisions=9, certified_scores=84, archived_incumbents=18, fields_per_incumbent=13)


def layout_check(inputs, base, workspace):
    record = inputs.json(base / 'layout/replay.json')
    manifest = inputs.raw(base / 'layout/replay_review.manifest.sha256').decode().splitlines()
    expected = [line.split()[0] for line in manifest if line.split()[1] == 'replay.json']
    require(len(expected) == 1, 'LAYOUT_RESULT_DIGEST_MISSING')
    inputs.verify(base / 'layout/replay.json', expected[0])
    metrics = layout_numbers(record)
    for path, expected in record['inputs'].items():
        if Path(path).is_relative_to(base):
            inputs.verify(path, expected)
        else:
            inputs.historical(path, stored_sha=expected)
    for name in ('certified_layout.py', 'placement_frontier.py'):
        relative = 'src/luggage_planning/luggage_planning/joint_operation/' + name
        original = next(path for path in record['inputs'] if path.endswith('/' + relative)
                        and '/tmp/elfin-compact-capacity-' not in path)
        inputs.verify(workspace / relative, record['inputs'][original])
    return metrics


def prefilter_numbers(record, index):
    rows = record['rows']
    indexed = [row for row in index['cases'] if row['kind'] == 'local']
    require(len(rows) == len(indexed) == 128, 'PREFILTER_WORKLOAD')
    witness_fields = ('case', 'request', 'response', 'request_sha256', 'response_sha256', 'request_id')
    membership_fields = (*witness_fields, 'expected_terminal_negative', 'native_positive', 'native_reason')
    declared, roles = [], []
    for row in indexed:
        require(type(row['control']) is bool and type(row['complete']) is bool, 'PREFILTER_INDEX_FLAGS')
        positive = row['complete'] and row['reason'] == 'LOCAL_PATHS_VALID'
        if positive:
            require(row['pick_branches'] > 0 and row['place_branches'] > 0, 'PREFILTER_UNQUALIFIED_POSITIVE')
        identity = tuple(row[key] for key in witness_fields)
        roles.append((*identity, row['kind'], row['control']))
        declared.append((*identity, row['case'] in ('seed0', 'seed2') and not row['control'], positive, row['reason']))
    require(len(set(roles)) == len(roles), 'PREFILTER_DUPLICATE_INDEX_ROLE')
    for row in rows:
        require(all(type(row[key]) is bool for key in ('expected_terminal_negative', 'native_positive',
                                                      'rejected', 'release_overlap')), 'PREFILTER_ROW_FLAGS')
    # The frozen index deliberately includes one witness in two roles. Match
    # its exact multiplicity; arbitrary duplicate replacement still fails.
    require(Counter(tuple(row[key] for key in membership_fields) for row in rows) == Counter(declared),
            'PREFILTER_INDEX_MEMBERSHIP_MISMATCH')
    prior_results = {}
    for row in rows:
        identity = tuple(row[key] for key in witness_fields)
        semantic = {key: value for key, value in row.items() if key != 'elapsed_s'}
        require(identity not in prior_results or prior_results[identity] == semantic,
                'PREFILTER_DUPLICATE_RESULT_DRIFT')
        prior_results[identity] = semantic
    negatives = [row for row in rows if row['expected_terminal_negative'] is True]
    positives = [row for row in rows if row['native_positive'] is True]
    require(len(negatives) == 107 and len(positives) == 19, 'PREFILTER_CONTROL_COUNTS')
    require(all(row['rejected'] is True and row['release_overlap'] is True for row in negatives), 'PREFILTER_MISSED_RELEASE_COLLISION')
    require(all(row['rejected'] is False and row['native_reason'] == 'LOCAL_PATHS_VALID' for row in positives), 'PREFILTER_FALSE_REJECTION')
    expected = dict(workload_count=128, archived_release_negatives=107, rejected_release_negatives=107,
                    native_legal_controls=19, legal_control_false_rejections=0, new_native_rpcs=0, gazebo_starts=0)
    require(all(record.get(key) == value for key,value in expected.items()), 'PREFILTER_SUMMARY_DISAGREES')
    return dict(**expected, unique_native_requests=len({row['request'] for row in rows}),
                duplicate_workload_memberships=len(rows)-len(prior_results),
                unique_native_legal_controls=len({row['request'] for row in positives}),
                positive_count_scope='indexed memberships; unique native witnesses reported separately')


def prefilter_check(inputs, base, workspace):
    record = inputs.json(base / 'prefilter/archive_replay.json')
    require(record['capture_complete'] is True and record['replay_possible'] is True, 'PREFILTER_CAPTURE')
    original_root = Path(__file__).resolve().parents[6]
    index = original_root / 'docs/status/evidence/placement_feasibility/20261127/input_index.json'
    inputs.verify(index, record['index_sha256'])
    metrics = prefilter_numbers(record, inputs.json(index))
    manifest = inputs.json(base / 'prefilter/manifest.json')
    for name in ('archive_replay.json','replay_archived.py'):
        artifact = next(row for row in manifest['artifacts'] if row['path'].endswith('/'+name))
        inputs.verify(base / 'prefilter' / name, artifact['sha256'])
    for name in ('target_geometry_prefilter.py', 'endpoints.py'):
        row = next(item for item in manifest['source_files'] if item['path'].endswith('/' + name))
        inputs.verify(workspace / row['path'], row['sha256'])
    for row in record['rows']:
        for key in ('request', 'response'):
            inputs.historical(row[key], raw_sha=row[key + '_sha256'])
    inputs.verify(index.with_name('target_analysis.json'), record['atlas_analysis_sha256'])
    return metrics


def benchmark_run(rows, corpus, mode, rss_cap):
    require(len(rows) == len(corpus), 'BENCHMARK_MISSING_ROWS')
    preparation, elapsed, rss = [], [], []
    for index, (row, source) in enumerate(zip(rows, corpus)):
        require(row['index'] == index and row['request_id'] == source['request_id'] and
                row['scene_sha256'] == source['scene_sha256'], 'BENCHMARK_REQUEST_IDENTITY')
        timings = row['diagnostics']['timings_s']
        require(mode != 'new' or 'scene_lookup' in timings, 'BENCHMARK_NEW_LOOKUP_TIMING_MISSING')
        preparation.append(sum(finite(timings.get(name, 0) if name == 'scene_lookup' else timings[name], name)
                               for name in ('scene_lookup', 'scene_decode', 'scene_build')))
        elapsed.append(finite(row['elapsed_s'], 'elapsed_s'))
        rss.append(finite(row['rss_bytes'], 'rss_bytes'))
        require(rss[-1] <= rss_cap, 'BENCHMARK_RSS_LIMIT')
        if mode == 'new':
            cache = row['diagnostics']['scene_cache']
            require(type(cache['hit']) is bool and 0 <= cache['retained_scenes'] <= 1, 'BENCHMARK_CACHE_BOUND')
            finite(cache['retained_cdr_bytes'], 'retained_cdr_bytes')
    require(rows, 'BENCHMARK_EMPTY')
    return dict(preparation_total_s=sum(preparation), request_p95_s=sorted(elapsed)[min(len(rows)-1,int(.95*len(rows)))],
                rss_max_bytes=max(rss), count=len(rows), request_total_s=sum(elapsed),
                cache_hits=sum(row['diagnostics'].get('scene_cache',{}).get('hit',False) for row in rows),
                retained_native_scenes_max=max(row['diagnostics'].get('scene_cache',{}).get('retained_scenes',0) for row in rows))


def benchmark_gate(runs):
    require(len(runs) == 10 and {(row['pair'],row['mode']) for row in runs} ==
            {(pair,mode) for pair in range(1,6) for mode in ('old','new')}, 'BENCHMARK_FIVE_PAIRS_REQUIRED')
    values = {mode:[row for row in runs if row['mode'] == mode] for mode in ('old','new')}
    before = statistics.median(row['preparation_total_s'] for row in values['old'])
    after = statistics.median(row['preparation_total_s'] for row in values['new'])
    p95_before = statistics.median(row['request_p95_s'] for row in values['old'])
    p95_after = statistics.median(row['request_p95_s'] for row in values['new'])
    require(before > 0 and p95_before > 0, 'BENCHMARK_ZERO_BASELINE')
    reduction, p95_ratio = 1-after/before, p95_after/p95_before
    require(reduction >= .20 and p95_ratio <= 1., 'BENCHMARK_NUMERIC_GATE')
    return dict(pairs=5, preparation_median_old_s=before, preparation_median_new_s=after,
                preparation_reduction_fraction=reduction, request_p95_median_old_s=p95_before,
                request_p95_median_new_s=p95_after, request_p95_ratio=p95_ratio)


def load_corpus(inputs, directory):
    corpus = inputs.rows(directory / 'corpus.jsonl')
    require(len(corpus) == 14459 and len({r['request_id'] for r in corpus}) == 14459, 'CORPUS_COUNT_OR_DUPLICATES')
    requests = inputs.raw(directory / 'requests.txt').decode().splitlines()
    require(requests == [row['request_sha256']+' '+row['request_file'] for row in corpus], 'CORPUS_REQUEST_LIST')
    for row in corpus:
        require(finite(row['budget_s'], 'budget_s') > 0, 'CORPUS_BUDGET')
        inputs.historical(row['request_file'], stored_sha=row['stored_sha256'], raw_sha=row['request_sha256'])
        inputs.historical(row['response_file'], raw_sha=row['response_sha256'])
    return corpus


def product_identity(inputs, directory, workspace):
    identity = inputs.json(directory / 'product_source_identity.json')
    require(identity['files'], 'CACHE_PRODUCT_IDENTITY_EMPTY')
    for name, expected in identity['files'].items():
        inputs.verify(workspace / name, expected)
    # Evidence source commit is historical. Current product bytes, not an
    # equality between historical commit and release HEAD, bind certification.
    require(identity['schema'] == 'snapshot-ik-product-source-v1' and len(identity['files']) == 4, 'CACHE_PRODUCT_IDENTITY_SCHEMA')
    prefix = inputs.raw(workspace / 'src/luggage_planning/CMakeLists.txt').split(b'if(BUILD_TESTING)')[0]
    require(digest(prefix) == identity['cmake_product_prefix_sha256'], 'CACHE_PRODUCT_BUILD_PREFIX_DRIFT')
    return identity


def performance_check(inputs, base, workspace):
    directory = base / 'scene_cache'
    manifest = inputs.json(directory / 'benchmark_manifest.json')
    require(manifest['capture_complete'] is True and manifest['required_requests'] == 14459 and
            manifest['required_pairs'] == 5 and manifest['rss_cap_bytes'] == 512*1024*1024, 'BENCHMARK_MANIFEST_INCOMPLETE')
    corpus = load_corpus(inputs, directory)
    inputs.verify(directory / 'corpus.jsonl', manifest['corpus_sha256'])
    inputs.verify(directory / 'requests.txt', manifest['requests_sha256'])
    inputs.verify(directory / 'model_parameters.yaml', manifest['model_parameters_sha256'])
    product_identity(inputs, directory, workspace)
    identity = inputs.json(directory / 'source_identity.json')
    harness = 'src/luggage_planning/test/snapshot_tool_ik_replay.cpp'
    inputs.verify(workspace / harness, identity['files'][harness])
    for filename in ('run_benchmark.py','analyze_benchmark.py','prepare_corpus.py'):
        inputs.verify(directory / filename)
    require(manifest['cpu_affinity'] == [30] and len(manifest['machine']) == 5 and
            manifest['process_address_space_cap_bytes'] == 2*1024**3 and manifest['wall_cap_s'] == 14400,
            'BENCHMARK_ENVIRONMENT_LIMITS')
    for binary in manifest['binaries'].values():
        inputs.verify(binary['path'], binary['sha256'])
    expected_order = [(pair,mode) for pair in range(1,6) for mode in (('old','new') if pair%2 else ('new','old'))]
    require([(row['pair'],row['mode']) for row in manifest['runs']] == expected_order, 'BENCHMARK_ALTERNATION')
    runs, samples, case_metrics = [], {}, {}
    for row in manifest['runs']:
        require(row['capture_complete'] is True and row['returncode'] == 0 and row['count'] == 14459, 'BENCHMARK_RUN_INCOMPLETE')
        inputs.verify(directory / row['rows'], row['sha256'])
        command = row['command']
        require(manifest['binaries'][row['mode']]['path'] in command and str(directory/'requests.txt') in command
                and str(directory/'model_parameters.yaml') in command, 'BENCHMARK_COMMAND_IDENTITY')
        require('taskset' in command and command[command.index('-c')+1] == ','.join(map(str,manifest['cpu_affinity'])), 'BENCHMARK_MACHINE_AFFINITY')
        raw_rows = inputs.rows(directory / row['rows'])
        metrics = benchmark_run(raw_rows, corpus, row['mode'], manifest['rss_cap_bytes'])
        samples[(row['pair'],row['mode'])] = raw_rows
        for case in sorted({item['case'] for item in corpus}):
            subset = [item for item,source in zip(raw_rows,corpus) if source['case'] == case]
            case_metrics.setdefault(case, []).append(dict(pair=row['pair'],mode=row['mode'],count=len(subset),
                preparation_total_s=sum(sum(item['diagnostics']['timings_s'].get(name,0) for name in
                    ('scene_lookup','scene_decode','scene_build')) for item in subset),
                request_total_s=sum(item['elapsed_s'] for item in subset),
                outcomes=dict(Counter(item['reason'] for item in subset)),rss_max_bytes=max(item['rss_bytes'] for item in subset)))
        for key in ('preparation_total_s','request_p95_s','rss_max_bytes'):
            same_number(metrics[key], row['metrics'][key], key)
        runs.append(dict(pair=row['pair'], mode=row['mode'], **metrics))
    gate = benchmark_gate(runs)
    summary = inputs.json(directory / 'benchmark_summary.json')
    require(manifest['pass_gate'] is True and summary['pass_gate'] is True, 'BENCHMARK_PRODUCER_NOT_COMPLETE')
    same_number(gate['preparation_reduction_fraction'],manifest['median_preparation_reduction'],'manifest preparation median')
    same_number(gate['request_p95_ratio'],manifest['median_request_p95_ratio'],'manifest P95 median')
    same_number(gate['preparation_reduction_fraction'],summary['median_preparation_reduction'],'summary preparation median')
    same_number(gate['request_p95_ratio'],summary['median_request_p95_ratio'],'summary P95 median')
    require(set(summary['case_metrics']) == set(case_metrics), 'BENCHMARK_CASE_SET')
    for case,computed in case_metrics.items():
        recorded = summary['case_metrics'][case]
        require(len(recorded) == len(computed), 'BENCHMARK_CASE_COUNT')
        for left,right in zip(computed,recorded):
            for key,value in left.items():
                if isinstance(value,float):
                    same_number(value,right[key],case+':'+key)
                else:
                    require(value == right[key], 'BENCHMARK_CASE_METRIC:' + key)
    require(len(summary['pairs']) == 5, 'BENCHMARK_SUMMARY_PAIRS')
    for pair, recorded in enumerate(summary['pairs'],1):
        old,new = samples[(pair,'old')],samples[(pair,'new')]
        transitions = Counter((a['reason'],b['reason']) for a,b in zip(old,new))
        require(recorded['pair'] == pair and {(row['old'],row['new']):row['count'] for row in recorded['outcome_transitions']} == dict(transitions), 'BENCHMARK_OUTCOME_DISCLOSURE')
        require(recorded['same_success_boolean'] == sum(a['success']==b['success'] for a,b in zip(old,new)), 'BENCHMARK_SUCCESS_DISCLOSURE')
        different = sum(a['success'] and b['success'] and a['joints'] != b['joints'] for a,b in zip(old,new))
        require(recorded['different_success_joints'] == different, 'BENCHMARK_JOINT_DISCLOSURE')
    for mode in ('old','new'):
        selected = [row for row in runs if row['mode'] == mode]
        expected = dict(rss_peak_bytes=max(row['rss_max_bytes'] for row in selected),rows=sum(row['count'] for row in selected),
                        retained_native_scenes_max=max(row['retained_native_scenes_max'] for row in selected),cache_hits=sum(row['cache_hits'] for row in selected))
        require(all(summary['resource'][mode][key] == value for key,value in expected.items()), 'BENCHMARK_RESOURCE_SUMMARY')
    return dict(**gate, requests_per_run=14459, runs=runs,
                source_identity='runtime source SHA equals isolated workspace; historical commit may differ')


def collision_rows(rows, corpus):
    require(len(rows) == len(corpus) and rows, 'COLLISION_CORPUS_COUNT')
    for index, (row, source) in enumerate(zip(rows,corpus)):
        require(row['index'] == index and all(row[name] == source[name] for name in
                ('request_id','request_sha256','scene_sha256')), 'COLLISION_CORPUS_IDENTITY')
        require(type(row['fresh_collision']) is bool and type(row['cached_collision']) is bool and
                row['fresh_collision'] == row['cached_collision'], 'COLLISION_PARITY_MISMATCH')
    return dict(count=len(rows), mismatches=0, collision_count=sum(row['fresh_collision'] for row in rows),
                clear_count=sum(not row['fresh_collision'] for row in rows), cache_hits=sum(row['cache_hit'] for row in rows))


def functional_rows(rows, native_log):
    matches = re.findall(r'fixed-state parity (\d+)/(\d+)', native_log)
    require(matches == [('530','530')], 'NATIVE_FIXED_COLLISION_CONTROL')
    controls = {row['control']:row for row in rows}
    positives = ('positive-cold','positive-warm','different-seed-target-same-scene','evicted-scene-positive')
    negatives = ('warm-limits-negative','warm-model-negative','warm-scene-sha-negative','collision-negative-cold','collision-negative-warm')
    require(len(rows) == len(controls) == 10 and set(controls) == set((*positives,*negatives,'eight-concurrent-independent-queries')), 'FUNCTIONAL_CONTROL_SET')
    require(all(controls[name]['success'] is True and controls[name]['complete'] is True and
                controls[name]['checked_states'] >= 2 for name in positives), 'FUNCTIONAL_POSITIVE')
    require(all(controls[name]['success'] is False for name in negatives), 'FUNCTIONAL_NEGATIVE')
    require(controls['eight-concurrent-independent-queries']['success'] is True, 'FUNCTIONAL_CONCURRENCY')
    for name in ('positive-warm','collision-negative-warm'):
        require(controls[name]['diagnostics']['scene_cache']['hit'] is True and controls[name]['checked_states'] > 0, 'FUNCTIONAL_WARM_PATH')
    return dict(fixed_collision_comparisons=530, fixed_collision_mismatches=0, service_controls=10, concurrent_queries=8)


def collision_check(inputs, base, workspace):
    directory = base / 'scene_cache'
    corpus = inputs.rows(directory / 'corpus.jsonl')
    require(len(corpus) == 14459, 'COLLISION_CORPUS_REQUIRED')
    manifest = inputs.json(directory / 'corpus_collision_parity_manifest.json')
    require(manifest['capture_complete'] is True and manifest['returncode'] == 0 and manifest['required_count'] == 14459, 'COLLISION_CAPTURE')
    inputs.verify(directory / 'corpus.jsonl', manifest['corpus_sha256'])
    inputs.verify(directory / 'product_source_identity.json', manifest['product_source_identity_sha256'])
    inputs.verify(workspace / 'src/luggage_planning/test/snapshot_scene_cache_corpus.cpp', manifest['source_sha256'])
    inputs.verify(directory / 'corpus_collision_parity_resource.log', manifest['resource_log_sha256'])
    resource = inputs.raw(directory / 'corpus_collision_parity_resource.log').decode()
    rss = re.findall(r'Maximum resident set size \(kbytes\):\s*(\d+)',resource)
    require(len(rss) == 1 and int(rss[0])*1024 == manifest['rss_peak_bytes'] <= 512*1024**2, 'COLLISION_RESOURCE_LIMIT')
    inputs.verify(directory / 'run_corpus_collision_parity.py')
    inputs.verify(directory / 'corpus_collision_parity.jsonl', manifest['rows_sha256'])
    for name,key in (('requests.txt','requests_sha256'), ('model_parameters.yaml','model_parameters_sha256')):
        inputs.verify(directory / name, manifest[key])
    metrics = collision_rows(inputs.rows(directory / 'corpus_collision_parity.jsonl'), corpus)
    for key,value in metrics.items():
        require(manifest[key] == value, 'COLLISION_SUMMARY:' + key)
    binary_matches = [Path(value) for value in manifest['command'] if Path(value).is_file()
                      and file_sha(value) == manifest['binary_sha256']]
    require(len(binary_matches) == 1, 'COLLISION_BINARY_IDENTITY')
    inputs.verify(binary_matches[0], manifest['binary_sha256'])
    control = inputs.json(directory / 'functional_controls_summary.json')
    inputs.verify(directory / 'product_source_identity.json', control['product_source_identity_sha256'])
    for name,key in (('native_controls.log','native_controls_sha256'), ('service_controls_final.jsonl','service_controls_sha256'),
                     ('source_identity.json','source_identity_sha256'), ('model_parameters.yaml','model_parameters_sha256')):
        inputs.verify(directory / name, control[key])
    controls = functional_rows(inputs.rows(directory / 'service_controls_final.jsonl'), inputs.raw(directory/'native_controls.log').decode())
    for key in ('fixed_collision_comparisons','fixed_collision_mismatches','concurrent_queries'):
        require(control[key] == controls[key], 'FUNCTIONAL_SUMMARY:' + key)
    product_identity(inputs, directory, workspace)
    return dict(**metrics, **controls)


def engineering_gate(base, workspace):
    inputs = Inputs()
    result = dict(schema='capacity-geometry-engineering-gate-v1', passed=False,
                  workspace=str(workspace), product_revision='',
                  checks={name:dict(passed=False,scope=CHECK_SCOPES[name],reason='not_run: prerequisites unavailable')
                          for name in REQUIRED_CHECKS}, inputs=inputs.hashes, scope=SCOPE,
                  historical_inputs=inputs.historical_hashes,
                  historical_input_scope='Verified at engineering qualification only; not live drift detection. Any historical replay must reverify every consumed original.')
    try:
        result['product_revision'] = workspace_identity(workspace)
        inputs.verify(Path(__file__))
        for filename in ('freeze.py','verify_dispatch.py','qualify_dispatch.py'):
            inputs.verify(base / 'contract' / filename)
        functions = (lambda: build_check(inputs,base,workspace,result['product_revision']),
                     lambda: install_check(inputs,base,workspace), lambda: installed_test_check(inputs,base,workspace),
                     lambda: layout_check(inputs,base,workspace), lambda: prefilter_check(inputs,base,workspace),
                     lambda: performance_check(inputs,base,workspace), lambda: collision_check(inputs,base,workspace))
        for name, function in zip(REQUIRED_CHECKS, functions):
            try:
                result['checks'][name] = dict(passed=True, scope=CHECK_SCOPES[name], metrics=function())
            except Exception as error:
                result['checks'][name] = dict(passed=False, scope=CHECK_SCOPES[name], reason=type(error).__name__+': '+str(error))
        for path, expected in list(inputs.hashes.items()):
            inputs.verify(path, expected)
        require(workspace_identity(workspace) == result['product_revision'], 'WORKSPACE_CHANGED_DURING_AUDIT')
        result['passed'] = all(result['checks'][name]['passed'] is True for name in REQUIRED_CHECKS)
    except Exception as error:
        result['reason'] = type(error).__name__+': '+str(error)
    result.update(historical_input_count=len(inputs.historical_hashes),
                  historical_input_bytes=sum(inputs.historical_sizes.values()))
    return result


def validate_gate(gate):
    require(gate['schema'] == 'capacity-geometry-engineering-gate-v1' and gate['passed'] is True, 'ENGINEERING_GATE_NOT_PASSED')
    require(all(gate['checks'].get(name,{}).get('passed') is True for name in REQUIRED_CHECKS), 'ENGINEERING_GATE_REQUIRED_CHECK')
    require(gate['scope']['spatial_geometry_update'] == 'not_evaluated', 'SPATIAL_SCOPE_OVERCLAIM')
    require(gate['inputs'] and all(Path(path).is_absolute() and re.fullmatch('[0-9a-f]{64}', expected)
            for path,expected in gate['inputs'].items()), 'ENGINEERING_GATE_INPUT_SCHEMA')


def bind_dispatch(bundle_path, gate_path):
    inputs = Inputs()
    result = dict(schema='capacity-geometry-offline-audit-v1', passed=False, scope=SCOPE,
                  gate=str(gate_path), inputs=inputs.hashes)
    try:
        gate = inputs.json(gate_path)
        validate_gate(gate)
        bundle = inputs.json(bundle_path)
        result.update(bundle_sha256=inputs.hashes[str(bundle_path.absolute())],
                      gate_sha256=inputs.hashes[str(gate_path.absolute())],
                      product_revision=gate['product_revision'], workspace=gate['workspace'], checks=gate['checks'])
        require(bundle['schema'] == 'current-policy-capacity-dispatch-v1', 'DISPATCH_SCHEMA')
        require(Path(bundle['engineering_gate']).absolute() == gate_path.absolute(), 'DISPATCH_GATE_PATH_MISMATCH')
        require(bundle['product_revision'] == gate['product_revision'] == workspace_identity(Path(gate['workspace']))
                and bundle['workspace'] == gate['workspace'], 'DISPATCH_PRODUCT_IDENTITY')
        expected = {**gate['inputs'], str(gate_path.absolute()):result['gate_sha256']}
        for path, value in expected.items():
            require(bundle['protected_files'].get(path) == value, 'GATE_INPUT_NOT_PROTECTED:' + path)
            inputs.verify(path, value)
        for path,value in bundle['protected_files'].items():
            inputs.verify(path,value)
        require(bundle['spatial_geometry_update'].startswith('not_evaluated'), 'DISPATCH_SPATIAL_SCOPE')
        result['passed'] = True
    except Exception as error:
        result['reason'] = type(error).__name__+': '+str(error)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base', type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument('--workspace', type=Path, default=Path('/tmp/elfin-capacity-geometry-20261127'))
    parser.add_argument('--bundle', type=Path)
    parser.add_argument('--gate', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    require(not args.output.exists(), 'OUTPUT_EXISTS_PRESERVE_PRIOR_ATTEMPT')
    require(bool(args.bundle) == bool(args.gate), 'BUNDLE_AND_GATE_REQUIRED_TOGETHER')
    result = bind_dispatch(args.bundle.absolute(), args.gate.absolute()) if args.bundle else engineering_gate(args.base.absolute(),args.workspace.absolute())
    with args.output.open('x') as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print(json.dumps(dict(passed=result['passed'], output=str(args.output),
                         failures={key:value.get('reason') for key,value in result.get('checks',{}).items() if not value['passed']},
                         reason=result.get('reason'))))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
