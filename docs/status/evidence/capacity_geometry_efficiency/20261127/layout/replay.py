"""Archived G7 decision A/B, each on its own actual map and certified set.

Run using run_replay.sh. This never rolls a counterfactual winner into a later
map and never certifies a new pose, path, or physical capacity claim.
"""
import argparse
import gzip
import hashlib
import io
import json
import random
from pathlib import Path
import sys
import tarfile
import traceback
import types

from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2
from uld_occ_observer.srv import ReadSurface
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_mapping.observer import identity_record, _owner_bridge
from luggage_planning.joint_operation.admission_replay import _decode
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform

ROOT = Path(__file__).resolve().parents[6]
ARCHIVE = ROOT / 'docs/status/evidence/compact_capacity_exploration/20261126'
FROZEN = Path('/tmp/elfin-compact-capacity-20261126')
CODE = 'src/luggage_planning/luggage_planning/joint_operation/'
FIELDS = ('upper_layer', 'support_height_m', 'depth_region', 'hull_boundary_voxels',
          'negative_remaining_rectangle_cells', 'negative_opening_area_cells',
          'fragments', 'neighbor_gap_m', 'negative_alignment_m', 'wall_gap_m',
          'layout_expansion_m2', 'motion_duration_ns', 'candidate_id')
INPUTS = {}


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read(path):
    path = Path(path)
    data = path.read_bytes()
    INPUTS[str(path)] = sha(data)
    return data


def module_from_bytes(name, data, origin):
    module = types.ModuleType('luggage_planning.joint_operation.' + name)
    module.__file__ = origin
    module.__package__ = 'luggage_planning.joint_operation'
    sys.modules[module.__name__] = module
    exec(compile(data, origin, 'exec'), module.__dict__)
    return module


def compare_scores(actual, expected, label):
    require(len(actual) == len(expected) == len(FIELDS), (label, 'score schema'))
    checks = {}
    for field, left, right in zip(FIELDS, actual, expected):
        # Integer cells, durations, identities, and bools are exact. Geometry
        # floats tolerate only 1e-12 absolute arithmetic roundoff.
        exact = isinstance(left, (str, bool, int)) and isinstance(right, (str, bool, int))
        okay = left == right if exact else abs(left - right) <= 1e-12
        require(okay, (label, field, left, right))
        checks[field] = dict(recomputed=left, archived=right, absolute_delta=
                            None if isinstance(left, (str, bool)) else abs(left-right))
    return checks


def load_surfaces(run):
    surfaces = {}
    fields = ('x', 'y', 'active_count', 'known_count', 'sensor_known_count', 'has_occupied', 'top_z')
    for row in map(json.loads, read(run / 'boundaries.jsonl').decode().splitlines()):
        if row['boundary'] != 'observer_read_surface_response':
            continue
        path = run / row['file']
        packed = read(path)
        require(sha(packed) == row['stored_sha256'], ('stored surface hash', str(path)))
        raw = gzip.decompress(packed)
        require(sha(raw) == row['sha256'], ('raw surface hash', str(path)))
        msg = deserialize_message(raw, ReadSurface.Response)
        if msg.status != 'OK' or not msg.done:
            continue
        identity = identity_record(msg.identity)
        columns = [dict(zip(fields, values)) for values in zip(*(getattr(msg, key) for key in fields))]
        surfaces.setdefault((identity['map_revision'], identity['geometry_hash']), []).append(
            dict(columns=columns, identity=identity, source=str(path)))
    return surfaces


def bind_surface(run, response, admission, surfaces, descriptor):
    inputs = admission['admission_inputs']
    key = (inputs['map_revision'], inputs['geometry_hash'])
    matches = surfaces.get(key, [])
    require(matches, ('missing ReadSurface revision+geometry', key))
    # A revision can carry several request/validity identities. All observed
    # column content must agree; never silently take the last dictionary value.
    columns = matches[0]['columns']
    require(all(item['columns'] == columns for item in matches), ('conflicting ReadSurface content', key))
    snapshot_path = run / 'admission' / sha(response.plan.request_id.encode()) / (inputs['snapshot_sha256']+'.json.gz')
    raw = gzip.decompress(read(snapshot_path))
    require(sha(raw) == inputs['snapshot_sha256'], ('snapshot hash', str(snapshot_path)))
    snapshot = json.loads(raw, object_hook=_decode)
    require(sha(snapshot['confirmed_record_json'] + snapshot['confirmation_json']) == inputs['surface_identity']
            == snapshot['surface_identity'], 'confirmed surface identity')
    require(snapshot['confirmed_record']['map_revision'] == key[0] and
            snapshot['confirmed_record']['geometry_hash'] == key[1], 'snapshot map binding')
    reconstructed = _owner_bridge().build_surface_map(columns,
        dict(descriptor, _resolution=admission['resolution_m']), matches[0]['identity'])
    require('error' not in reconstructed, ('surface bridge', reconstructed.get('error')))
    surface = snapshot['surface']
    reconstructed['origin_local'] = [-size / 2 for size in reconstructed['inner_size'][:2]]
    require(reconstructed['origin_local'] == snapshot['confirmed_record']['origin_xy_container'],
            'ReadSurface centered-grid origin differs from confirmed origin')
    # These are the complete FrontierRanking surface inputs, plus confidence
    # and grid dimensions. Snapshot contains its original confirmation record.
    checked = ('height', 'state', 'confidence', 'resolution', 'origin_local',
               'geometry_descriptor', 'inner_size', 'nx', 'ny')
    for field in checked:
        require(reconstructed[field] == surface[field], ('snapshot/ReadSurface differs', field))
    return surface, dict(map_revision=key[0], geometry_hash=key[1], surface_identity=inputs['surface_identity'],
        snapshot_source=str(snapshot_path), read_surface_sources=[item['source'] for item in matches],
        read_surface_identities=[item['identity'] for item in matches],
        equal_column_captures=len(matches), checked_surface_fields=checked)


def certified_order(trace, counts):
    """Bind each successful certificate within the native stream, not wall time.

    Preparation/admission rows precede the native trace as separate streams.
    timed_legs is bracketed by CID-tagged time_parameterization and
    whole_chain_certification timing rows before its PLAN_READY branch.
    """
    ready, pending, last_parameterized = [], None, None
    for index, row in enumerate(trace):
        if row[0] == 'timing_interval' and row[1:3] == ['native_planner', 'time_parameterization']:
            last_parameterized = (row[-1], index)
        elif row[0] == 'timed_legs':
            require(last_parameterized is not None, ('unbound timed_legs', index))
            pending = dict(candidate_id=last_parameterized[0], duration_ns=sum(leg[2] for leg in row[1]),
                           parameterization_trace_index=last_parameterized[1], timed_legs_trace_index=index,
                           whole_chain_trace_indices=[], legs=row[1])
            last_parameterized = None
        elif row[0] in ('timing', 'timing_interval') and row[1:3] == ['native_planner', 'whole_chain_certification']:
            if pending is not None:
                require(row[-1] == pending['candidate_id'], ('whole-chain CID differs', index))
                pending['whole_chain_trace_indices'].append(index)
        elif len(row) > 1 and row[1] == 'SUCCESSFUL_PATH_RECERTIFIED':
            raise ValueError(('not_evaluated: cached recertification duration is not implemented', index))
        elif len(row) > 1 and row[1] == 'PLAN_READY':
            require(pending is not None and pending['whole_chain_trace_indices'], ('unbound PLAN_READY', index))
            cid = pending['candidate_id']
            require(cid in counts and row[0].startswith(cid + ':pick:'), ('PLAN_READY CID differs', index, cid))
            pending.update(plan_ready_trace_index=index, branch_id=row[0])
            ready.append(pending)
            pending = None
    require(len(ready) == len(counts), ('missing certificate', len(ready), len(counts)))
    require(len({item['candidate_id'] for item in ready}) == len(ready), 'repeated CID requires occurrence mapping')
    require({item['candidate_id'] for item in ready} == set(counts), 'certified candidate set mismatch')
    return ready


def main(result):
    config_path = FROZEN / 'src/luggage_description/config/scene_tf_deploy_update.yaml'
    config_bytes = read(config_path)
    config = load_scene_tf_config(str(config_path))
    descriptor = descriptor_from_scene_config(config).descriptor()
    aperture = ApertureGeometry.from_scene(config)
    current_sources = {name: read(ROOT / CODE / (name+'.py')) for name in ('certified_layout', 'placement_frontier')}
    new_selector = module_from_bytes('_ab_new_selector', current_sources['certified_layout'], str(ROOT / CODE / 'certified_layout.py')).CertifiedLayoutSelection
    new_ranker = module_from_bytes('_ab_new_ranker', current_sources['placement_frontier'], str(ROOT / CODE / 'placement_frontier.py')).FrontierRanking
    for case in ('original3', 'seed0', 'seed2'):
        case_root = ARCHIVE / 'evaluation_g7' / case
        manifest = json.loads(read(case_root / 'manifest.json'))
        receipt = json.loads(read(Path(manifest['build_receipt'])))
        with tarfile.open(fileobj=io.BytesIO(read(case_root / manifest['source_archive'])), mode='r:gz') as archive:
            source_bytes = {}
            for name in ('certified_layout', 'placement_frontier'):
                member = CODE + name+'.py'
                source_bytes[name] = archive.extractfile(member).read()
                require(sha(source_bytes[name]) == receipt['source_before'][member], ('archive/build source mismatch', member))
            require(archive.extractfile('src/luggage_description/config/scene_tf_deploy_update.yaml').read() == config_bytes,
                    'scene differs from archived source')
        old_selector = module_from_bytes('_ab_old_selector_'+case, source_bytes['certified_layout'], case+':archived/certified_layout.py').CertifiedLayoutSelection
        old_ranker = module_from_bytes('_ab_old_ranker_'+case, source_bytes['placement_frontier'], case+':archived/placement_frontier.py').FrontierRanking
        run = case_root / 'runtime/prepare'
        surfaces = load_surfaces(run)
        layout = json.loads(read(ARCHIVE / 'comparison' / ('g7_'+case+'_layout/layout.json')))
        for box in layout['boxes']:
            raw = read(Path(box['source']))
            require(sha(raw) == box['source_sha256'], 'Prepare response source hash')
            response = deserialize_message(raw, PrepareJointOperationV2.Response)
            require(response.plan.plan_digest == box['plan_digest'], 'plan digest')
            trace = json.loads(response.trace_json)
            admission_rows = [row for row in trace if row[0] == 'bound_placement_admission']
            count_rows = [row for row in trace if row[0] == 'certified_hull_boundary_voxels']
            # This corpus has distinct candidate IDs. Explicitly fail on repeats
            # instead of silently losing certificate/admission occurrences.
            require(len({row[1] for row in admission_rows}) == len(admission_rows), 'repeated admission CID')
            require(len({row[1] for row in count_rows}) == len(count_rows), 'repeated count CID')
            admissions = {row[1]: row[2] for row in admission_rows}
            counts = {row[1]: row[2] for row in count_rows}
            ready = certified_order(trace, counts)
            first = admissions[ready[0]['candidate_id']]
            surface, binding = bind_surface(run, response, first, surfaces, descriptor)
            old_ranking = old_ranker(box['dimensions'], surface, aperture=aperture)
            new_ranking = new_ranker(box['dimensions'], surface, aperture=aperture)
            old = old_selector()
            new = new_selector(area_tolerance_cells=new_ranking.layout_area_tolerance_cells)
            scores, old_events = [], []
            old_winner = None
            for certificate_index, item in enumerate(ready):
                cid = item['candidate_id']
                admission = admissions[cid]
                require(admission['accepted'], ('certified without admission', cid))
                for field in ('surface_identity', 'snapshot_sha256', 'geometry_hash', 'map_revision'):
                    require(admission['admission_inputs'][field] == first['admission_inputs'][field], ('mixed decision snapshot', field))
                require(admission['admission_inputs']['attachment']['measured_dimensions_wdh'] == box['dimensions'],
                        ('measured dimensions differ from archived admission', cid))
                pose = admission['admission_inputs']['settled_box_pose_container']
                candidate = PlacementCandidate(cid, Transform(tuple(pose['translation']), tuple(pose['quaternion_xyzw'])))
                old_base, new_base = old_ranking.solution_key(candidate), new_ranking.solution_key(candidate)
                old_score = (*old_base[:3], counts[cid], *old_base[3:], item['duration_ns'], cid)
                new_score = (*new_base[:3], counts[cid], *new_base[3:], item['duration_ns'], cid)
                compare_scores(new_score, old_score, (case, box['index'], cid, 'old/new scorer parity'))
                chosen_score, chosen_index = old.retain(old_score, certificate_index)
                if chosen_index != old_winner:
                    old_events.append((chosen_index, chosen_score))
                    old_winner = chosen_index
                new_score, new_winner = new.retain(new_score, certificate_index)
                scores.append(dict(certificate_index=certificate_index, candidate_id=cid, score=list(old_score),
                    settled_box_pose_container=pose, timing_binding=item, old_new_score_parity='pass'))
            archived = [row for row in trace if row[0] == 'incumbent']
            require(len(old_events) == len(archived), ('incumbent event count', case, box['index']))
            parity = []
            for (index, score), row in zip(old_events, archived):
                require(score[-1] == row[1], ('incumbent CID mismatch', case, box['index']))
                parity.append(dict(certificate_index=index, fields=compare_scores(score, row[2],
                    (case, box['index'], 'archived incumbent')), archived_event_time=row[3]))
            require(scores[old_winner]['candidate_id'] == box['candidate_id'], 'final archived winner mismatch')
            record = dict(case=case, box_index=box['index'], measured_dimensions_wdh=box['dimensions'],
                plan_digest=box['plan_digest'], surface_binding=binding, certified_scores=scores,
                old_winner=scores[old_winner], new_winner=scores[new_winner],
                changed=old_winner != new_winner, area_tolerance_cells=new_ranking.layout_area_tolerance_cells,
                old_incumbent_parity=parity, new_decision=new.last_decision,
                old_source_hashes={name:sha(data) for name,data in source_bytes.items()})
            # Stable identifiers allow arrival-order checks without pretending
            # historical native timings or map prefixes were rerun.
            randomizer = random.Random(20261127)
            for _ in range(16):
                order = list(scores)
                randomizer.shuffle(order)
                shuffled = new_selector(area_tolerance_cells=new_ranking.layout_area_tolerance_cells)
                for entry in order:
                    _, selected = shuffled.retain(tuple(entry['score']), entry['candidate_id'])
                require(selected == scores[new_winner]['candidate_id'], 'new selector order dependence')
            record['arrival_order_checks'] = 16
            result['decisions'].append(record)
            print(case, box['index'], 'certified', len(scores), 'incumbents', len(parity), 'changed', record['changed'], flush=True)
    require(len(result['decisions']) == 9, 'nine decisions required')
    for name, data in current_sources.items():
        require((ROOT / CODE / (name+'.py')).read_bytes() == data, ('source changed during replay', name))
    # Installed helper bytes must match the G7 production build receipt.
    # Generated ROS wire modules are recorded separately from source matches.
    source_by_hash = {}
    for source, digest in receipt['source_before'].items():
        source_by_hash.setdefault(digest, []).append(source)
    helpers = []
    for name, module in sorted(sys.modules.copy().items()):
        filename = getattr(module, '__file__', None)
        if not filename or not str(filename).startswith(str(FROZEN / 'install-production')):
            continue
        path = Path(filename)
        if not path.is_file():
            continue
        digest = sha(read(path))
        matches = source_by_hash.get(digest, [])
        generated = name.startswith(('luggage_msgs', 'uld_occ_observer'))
        require(matches or generated, ('installed helper differs from G7 receipt', name, str(path)))
        helpers.append(dict(module=name, path=str(path), sha256=digest,
                            receipt_sources=matches, generated_wire_module=generated))
    result['installed_module_bindings'] = helpers
    read(Path(__file__))
    read(Path(__file__).with_name('run_replay.sh'))
    require(sum(len(row['certified_scores']) for row in result['decisions']) == 84, '84 certified scores required')
    require(sum(len(row['old_incumbent_parity']) for row in result['decisions']) == 18, '18 incumbent events required')
    result.update(status='pass', original_incumbent_parity='pass',
        certified_scores=sum(len(row['certified_scores']) for row in result['decisions']),
        archived_incumbents=sum(len(row['old_incumbent_parity']) for row in result['decisions']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    require(not args.output.exists(), 'output exists; choose a new attempt path')
    result = dict(status='not_evaluated', scope=__doc__, inputs=INPUTS, score_fields=FIELDS, decisions=[],
                  physical_capacity='not_evaluated', counterfactual_prefix='not_run', missing_inputs=[])
    failed = None
    try:
        main(result)
    except Exception as error:
        result['missing_inputs'].append(str(error))
        result['failure_traceback'] = traceback.format_exc()
        failed = error
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    if failed:
        raise failed
