"""Audit an opt-in local held campaign from sealed files, never controller state."""
import argparse
from collections import Counter
import csv
import gzip
from hashlib import sha256
import json
from math import pi, radians, remainder
from pathlib import Path

from luggage_description.placement_rotation import placement_rotation
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.placement_prior.contracts import Transform

from .audit_entry_route import audit_path, sealed
from .audit_held import read
from .audit_outcomes import outcome
from .entry_export import CHECKPOINT, CONTENT, MODEL, SCENE, field_robot
from .held_scene import WORLD, known_geometry, s20_model
from .visual.export import NATIVE_SHA256
from .workload import AUTO, CASES_SHA256, DIRECTIONS, sizes

WORLDS = ('direct','single','cross','shift','turn','fresh','side')
BOXES = ('carryon','standard','carryon','R08','R08','R08','carryon')


def _requests(path, keys):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert [(r[keys[0]],r[keys[1]]) for r in rows] == [*DIRECTIONS,AUTO]
    return rows


def _screen(stats, source, world, wdh):
    geometry = known_geometry(wdh)
    assert stats['enabled'] and stats['source'] == source and tuple(stats['wdh']) == wdh
    assert Transform(**stats['world_from_container']) == world
    assert Transform(**stats['tcp_from_box']) == Transform(
        geometry.t_tool_box_translation,geometry.t_tool_box_quaternion_xyzw)
    skipped = set(stats['excluded_ids'])
    assert len(skipped) == len(stats['excluded_ids']) == stats['skipped']
    assert stats['raw'] == stats['enumerated'] + len(skipped)
    probes = stats['floor_probes']
    for batch in probes:
        count = len(batch['centers_container'])
        assert len(batch['indices']) == count and batch['skipped'] == len(set(batch['excluded']))
        assert all(0 <= i < count for i in batch['excluded'])
    return dict(raw=stats['raw'], skipped=stats['skipped'], retained=stats['enumerated'],
                contact_calls=stats['support_calls'], volume_calls=stats['volume_calls'],
                floor_probes=sum(len(b['indices']) for b in probes),
                floor_skipped=sum(b['skipped'] for b in probes))


def controlled(root, model, *, legacy=False):
    for i, name in enumerate(WORLDS):
        path = root/f'world{i}'/'native'
        records = sealed(path, model)
        for row in _requests(path/'results.jsonl', ('pose','yaw')):
            assert row['scenario'] == name and row['label'] == f"{name}-{row['pose']}-{row['yaw']}"
            assert row['name'] == BOXES[i] and not row['fault']
            folder = path/row['label']
            route = audit_path(path,model,records,row)
            if route:
                assert read(folder/'audit.json')['route'] == route
            attempts = read(folder/'attempts.json')
            assert len(attempts) == row['attempted'] <= 8
            reason, stages = outcome(row,attempts)
            counts = []
            if not legacy:
                screens = read(folder/'screen.json')
                assert len(screens) == int(name in ('direct','shift','turn','side'))
                for stats in screens:
                    assert (stats['pose_id'],stats['yaw_deg']) == (row['pose'],row['yaw'])
                    counts.append(_screen(stats,row['source'],WORLD,sizes()[row['name']]))
            yield dict(world=name, box=row['name'], pose=row['pose'], yaw=row['yaw'],
                       result=reason, deadlines=stages, scans=row['scans'], releases=row['release_count'],
                       prepared=row['planned'], complete=row['complete'], digest=route, counts=counts,
                       solves=sum(t['motion']!='not_evaluated' for t in attempts),
                       wall_s=row['wall_s'], evidence=str(folder.relative_to(root)))


def grid_cell(c):
    return ([float(c[f'{axis}_m']) for axis in 'xyz'], float(c['yaw_rad']),
            c['volume_verified'] == 'True' and c['first_reason'] == 'ok')


def field_target_status(row, candidates):
    """Do not lose a new geometric target or count it as a verified closed loop."""
    accepted = [c for c in row['diagnostics']['checks'] if c['accepted']]
    if len(accepted) != len(row['targets']) or len(row['support']) != len(accepted):
        raise ValueError('INCOMPLETE_TARGET_BINDING')
    for check, target, proof in zip(accepted, row['targets'], row['support'], strict=True):
        xyz, yaw, feasible = candidates.get(check['candidate_id'], (None, None, False))
        rotation = placement_rotation(target['quaternion_xyzw'])
        requested = row['pose_id']
        direction = (not rotation.depth_up if requested == 'auto' else
                     rotation.pose_id == requested and
                     abs(remainder(rotation.yaw - radians(row['yaw_deg']), 2*pi)) < 1e-9)
        if (not feasible or not direction or not abs(remainder(rotation.yaw - yaw, 2*pi)) < 1e-9
                or xyz != target['translation'] or check['center_container'] != xyz
                or check['quaternion_xyzw_container'] != target['quaternion_xyzw']
                or proof['source_digest'] != row['source']
                or proof['execution_permit'] or not check['volume_checked']
                or abs(proof['requested_bottom_z_container'] -
                       (xyz[2]-rotation.extents(row['wdh'])[2]/2)) > 1e-9):
            raise ValueError('UNBOUND_FIELD_TARGET')
    return 'requires_field_qualification' if accepted else 'no_admitted_candidate'


def field(root):
    path = root/'survey'
    meta = read(path/'source.json')
    assert meta['scope'] == 'held_field_screen' and meta['source']['map_revision'] == 1948
    assert meta['source']['content_sha256'] == CONTENT and meta['checkpoint'] == CHECKPOINT
    assert meta['cases'] == CASES_SHA256 and meta['model'] == MODEL and meta['scene'] == SCENE
    assert sha256((path/'native.bin').read_bytes()).hexdigest() == NATIVE_SHA256
    _, world = field_robot(Path(meta['path'])/'scene.yaml')
    for name, wdh in sizes().items():
        for row in _requests(path/name/'requests.jsonl', ('pose_id','yaw_deg')):
            pose, yaw = row['pose_id'], row['yaw_deg']
            stem = f'{name}/{pose}-{yaw}'
            assert row['case_id'] == name and tuple(row['wdh']) == wdh
            assert row['source'] == CONTENT and row['scene'] == SCENE and row['model'] == MODEL
            assert row['grid'] == stem+'.csv.gz' and row['trace'] == stem+'.json.gz'
            assert not row['execution_permit'] and row['motion'] == row['feedback'] == 'not_evaluated'
            with gzip.open(path/row['trace'],'rt') as f:
                stats = json.load(f)
            assert (stats['pose_id'],stats['yaw_deg']) == (pose,yaw)
            counts = _screen(stats, CONTENT, world, wdh)
            candidates = {}
            reasons = Counter()
            with gzip.open(path/row['grid'],'rt') as stream:
                for c in csv.DictReader(stream):
                    key = c['candidate_id']
                    assert key not in candidates
                    candidates[key] = grid_cell(c)
                    if c['first_reason'] != 'ok':
                        reasons[c['first_reason']] += 1
            assert len(candidates) == counts['retained'] == row['diagnostics']['enumerated']
            assert not candidates.keys() & set(stats['excluded_ids'])
            assert reasons == row['diagnostics']['reject_histogram']
            assert all(s['source_kind']=='field' and s['field_status']=='not_evaluated'
                       for s in row['support'])
            proof = row['rejected_example']
            if row['diagnostics']['best_rejected']:
                assert proof['source_digest'] == CONTENT and proof['source_kind'] == 'field'
                assert proof['field_status'] == 'not_evaluated' and not proof['execution_permit']
            proofs = row['support'] or ([proof] if proof else [])
            yield dict(world='R1948', box=name, pose=pose, yaw=yaw, result=field_target_status(row,candidates),
                       complete=False, prepared=False, releases=0, solves=0, scans=0, counts=counts,
                       qualification='not_evaluated', targets=len(row['targets']),
                       missing=sorted({item for p in proofs for item in p['missing']}),
                       evidence='survey/'+row['grid'])


def audit(root, *, legacy=False):
    if not __debug__:
        raise RuntimeError('Audit needs enabled assertions')
    model = EndpointModel(*s20_model(), position_tolerance_m=.002, orientation_tolerance_rad=.02)
    trials = list(controlled(root, model, legacy=legacy))
    assert len(trials)==63
    for world in WORLDS:
        complete = [r for r in trials if r['world']==world and r['complete']]
        assert any(r['pose']=='auto' for r in complete)
        assert any(r['pose'] in ('WDH','DWH') for r in complete)
        if world=='side':
            assert {'WHD','HWD'} <= {r['pose'] for r in complete}
        if world=='shift':
            assert any(r['pose']=='WDH' and r['solves']>1 for r in complete)
        if world=='turn':
            assert not any(r['pose']=='WDH' for r in complete)
        assert all(r['scans']==int(world=='fresh') for r in complete)
    report = dict(revision=(root/'revision').read_text().strip(), controlled=trials,
                  controlled_outcomes=dict(Counter(r['result'] for r in trials)),
                  simulated_feedback=True, execution_permit=False)
    if legacy:
        return report
    report['offsets'] = []
    for shift in (-20,20):
        path = root/f'offset{shift}'/'native'
        item = read(path/'pre-pick.json')
        assert item['scope']=='controlled_pre_pick' and item['w_mm']==shift and not item['execution_permit']
        row = item['outcome']
        digest = audit_path(path,model,sealed(path,model),row,w_mm=shift)
        assert digest and row['complete']
        report['offsets'].append(dict(w_mm=shift,digest=digest,seconds=row['wall_s'],releases=row['release_count']))
    report['field'] = list(field(root))
    assert len(report['field']) == 135
    totals = Counter()
    for record in report['field']:
        totals.update(record['counts'])
    report['field_counts'] = dict(totals)
    report['field_targets'] = sum(r['targets'] for r in report['field'])
    report['independent_field_positive'] = 'not_evaluated'
    report['field_complete'] = 0
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('--legacy',action='store_true')
    args = parser.parse_args()
    print(json.dumps(audit(args.root,legacy=args.legacy),indent=2,allow_nan=False))
