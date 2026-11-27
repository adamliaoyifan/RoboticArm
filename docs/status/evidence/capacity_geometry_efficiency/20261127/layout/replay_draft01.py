"""Read-only score A/B: each archived decision keeps its own actual prior map."""
import gzip
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2
from uld_occ_observer.srv import ReadSurface
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_mapping.observer import identity_record, _owner_bridge
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry
from luggage_planning.joint_operation.certified_layout import CertifiedLayoutSelection
from luggage_planning.joint_operation.placement_frontier import FrontierRanking
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform

ROOT = Path('/home/adamliao/work/elfin_humble_ws')
ARCHIVE = ROOT/'docs/status/evidence/compact_capacity_exploration/20261126'
FROZEN = Path('/tmp/elfin-compact-capacity-20261126')
OUT = Path(__file__).resolve().parent
INPUTS = {}


def read(path):
    data = path.read_bytes()
    INPUTS[str(path)] = hashlib.sha256(data).hexdigest()
    return data


def main():
    config_path = FROZEN/'src/luggage_description/config/scene_tf_deploy_update.yaml'
    read(config_path)
    config = load_scene_tf_config(str(config_path))
    descriptor = descriptor_from_scene_config(config).descriptor()
    aperture = ApertureGeometry.from_scene(config)
    records = []
    for case in ('original3', 'seed0', 'seed2'):
        run = ARCHIVE/'evaluation_g7'/case/'runtime/prepare'
        surfaces = {}
        for row in map(json.loads, read(run/'boundaries.jsonl').decode().splitlines()):
            if row['boundary'] != 'observer_read_surface_response':
                continue
            packed = read(run/row['file'])
            assert hashlib.sha256(packed).hexdigest() == row['stored_sha256']
            raw = gzip.decompress(packed)
            assert hashlib.sha256(raw).hexdigest() == row['sha256']
            msg = deserialize_message(raw, ReadSurface.Response)
            assert msg.status == 'OK' and msg.done
            identity = identity_record(msg.identity)
            assert identity['geometry_hash'] == descriptor['geometry_hash']
            fields = ('x', 'y', 'active_count', 'known_count', 'sensor_known_count', 'has_occupied', 'top_z')
            columns = [dict(zip(fields, values)) for values in zip(*(getattr(msg, k) for k in fields))]
            surfaces[(identity['epoch'], identity['map_revision'])] = (columns, identity, str(run/row['file']))
        layout = json.loads(read(ARCHIVE/'comparison'/f'g7_{case}_layout/layout.json'))
        for box in layout['boxes']:
            raw = read(Path(box['source']))
            assert hashlib.sha256(raw).hexdigest() == box['source_sha256']
            response = deserialize_message(raw, PrepareJointOperationV2.Response)
            assert response.plan.plan_digest == box['plan_digest']
            trace = json.loads(response.trace_json)
            admissions = {r[1]: r[2] for r in trace if r[0] == 'bound_placement_admission'}
            counts = {r[1]: r[2] for r in trace if r[0] == 'certified_hull_boundary_voxels'}
            archived_incumbents = [r for r in trace if r[0] == 'incumbent']
            first = admissions[next(iter(counts))]
            map_id = first['admission_inputs']['surface_identity']
            columns, identity, surface_path = surfaces[(map_id['epoch'], map_id['map_revision'])]
            surface = _owner_bridge().build_surface_map(columns,
                dict(descriptor, _resolution=first['resolution_m']), identity)
            ranking = FrontierRanking(box['dimensions'], surface, aperture=aperture)
            # PLAN_READY follows the precise timed draft. Failed certifications
            # cannot become scored candidates; repeated plans remain separate.
            ready, timed = [], None
            for row in trace:
                if row[0] == 'timed_legs':
                    timed = sum(leg[2] for leg in row[1])
                elif len(row) > 1 and row[1] == 'PLAN_READY':
                    matches = [cid for cid in counts if row[0].startswith(cid+':pick:')]
                    assert len(matches) == 1 and timed is not None
                    ready.append((matches[0], timed)); timed = None
            assert len(ready) == len(counts), (case, box['index'], len(ready), len(counts))
            old = CertifiedLayoutSelection()
            new = CertifiedLayoutSelection(area_tolerance_cells=ranking.layout_area_tolerance_cells)
            scores, old_events = [], []
            old_winner = None
            for cid, duration in ready:
                adm = admissions[cid]
                assert adm['accepted']
                current_id = adm['admission_inputs']['surface_identity']
                assert current_id == map_id
                pose = adm['admission_inputs']['settled_box_pose_container']
                candidate = PlacementCandidate(cid, Transform(tuple(pose['translation']), tuple(pose['quaternion_xyzw'])))
                base = ranking.solution_key(candidate)
                score = (*base[:3], counts[cid], *base[3:], duration, cid)
                scores.append(dict(candidate_id=cid, score=score))
                chosen_score, chosen = old.retain(score, cid)
                if chosen != old_winner:
                    old_events.append((chosen, chosen_score)); old_winner = chosen
                new_score, new_winner = new.retain(score, cid)
            assert old_winner == box['candidate_id']
            assert len(old_events) == len(archived_incumbents)
            for (cid, score), row in zip(old_events, archived_incumbents):
                assert cid == row[1]
                assert np.allclose(score[:-1], row[2][:-1], rtol=0, atol=1e-12)
            records.append(dict(case=case, box_index=box['index'], surface_source=surface_path,
                surface_identity=map_id, certified_scores=scores, old_winner=old_winner,
                new_winner=new_winner, changed=old_winner != new_winner,
                area_tolerance_cells=ranking.layout_area_tolerance_cells, decision=new.last_decision))
            print(case, box['index'], 'certified',len(ready),'changed',old_winner != new_winner, flush=True)
    result = dict(scope=__doc__, inputs=INPUTS, decisions=records,
        original_incumbent_parity='pass', physical_capacity='not_evaluated',
        counterfactual_prefix='not_run', note='Per-decision frozen real maps; no stitched rollout.')
    with (OUT/'replay.json').open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
