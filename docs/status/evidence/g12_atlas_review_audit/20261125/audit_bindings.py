"""Read archived requests only; isolate D4 scene binding and extra-seed parity."""
import gzip
import hashlib
import importlib.util
import json
from pathlib import Path
import time

import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from luggage_msgs.srv import RefineSnapshotToolTargetV2
from moveit_msgs.msg import PlanningScene

ROOT = Path('/home/adamliao/work/elfin_humble_ws')
BASE = ROOT / 'docs/status/evidence/g12_atlas_native_timing/20261124'
OUT = Path(__file__).resolve().parent


def sha(data):
    return hashlib.sha256(data).hexdigest()


def plane_id(request_id):
    branch, rest = request_id.split(':aperture:', 1)
    return branch + ':aperture:' + ':'.join(rest.split(':')[:2])


def main():
    started = time.monotonic()
    imported = BASE / 'claude_review/audit.py'
    spec = importlib.util.spec_from_file_location('review_geometry', imported)
    geometry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(geometry)  # Import helpers; do not invoke its main().
    # Synthetic SAT/pose controls before reading request evidence.
    zero, eye, half = np.zeros(3), np.eye(3), np.ones(3)
    assert geometry.my_sat_overlap(zero, eye, half, np.array([2., 0., 0.]), eye, half)
    assert not geometry.my_sat_overlap(zero, eye, half, np.array([3., 0., 0.]), eye, half)
    assert plane_id('branch:aperture:1:2:seed:plane') == 'branch:aperture:1:2'
    records = json.loads((BASE / 'carry_native01/summary.json').read_text())['records']
    records = {row['file']: row for row in records}
    rows = [json.loads(line) for line in (BASE / 'native_call_index.jsonl').read_text().splitlines()]
    stored_read = 0
    decompressed_read = 0
    decoded = {}

    def request(row):
        nonlocal stored_read, decompressed_read
        name = row['request_file']
        if name not in decoded:
            data = (BASE / 'carry_native01' / name).read_bytes()
            stored_read += len(data)
            assert sha(data) == records[name]['stored_sha256']
            data = gzip.decompress(data)
            decompressed_read += len(data)
            assert sha(data) == row['request_sha256'] == records[name]['sha256']
            req = deserialize_message(data, RefineSnapshotToolTargetV2.Request)
            assert sha(bytes(req.scene_cdr)) == req.scene_sha256
            decoded[name] = req
        return decoded[name]

    representatives = {}
    online_ids = set()
    for row in rows:
        if row['mode'] == 'online':
            online_ids.add(row['wire_request_id'])
            representatives.setdefault(plane_id(row['wire_request_id']), row)
    scenes = {}

    def scene_geometry(req):
        if req.scene_sha256 not in scenes:
            scene = deserialize_message(bytes(req.scene_cdr), PlanningScene)
            attached = scene.robot_state.attached_collision_objects
            assert len(attached) == 1
            assert attached[0].link_name == attached[0].object.header.frame_id == 'suction_contact_frame'
            voxels = []
            for obj in scene.world.collision_objects:
                if obj.id.startswith('placement-prior-occ-voxel-'):
                    assert obj.header.frame_id == 'world'
                    voxels.append(geometry.box_of(obj, geometry.IDENT7))
            assert voxels
            scenes[req.scene_sha256] = dict(attached=attached[0].object, voxels=voxels,
                centers=np.array([v[0] for v in voxels]),
                extents=np.array([np.abs(v[1]) @ v[2] for v in voxels]),
                attached_sha256=sha(serialize_message(attached[0])),
                world_sha256=sha(serialize_message(scene.world)))
        return scenes[req.scene_sha256]

    def overlap(context, req):
        center, rotation, half = geometry.box_of(context['attached'], geometry.pose_of(req.world_from_tool))
        broad = np.all(np.abs(context['centers'] - center) <= context['extents'] + np.abs(rotation) @ half + 1e-12, axis=1)
        hits = [i for i in np.flatnonzero(broad)
                if geometry.my_sat_overlap(center, rotation, half, *context['voxels'][i])]
        return center, bool(hits)

    engineering = {r['plane_id']: r for r in json.loads((BASE / 'plane_payload01.json').read_text())['rows']}
    reviewed = {r['plane_id']: r for r in json.loads((BASE / 'claude_review/d4_full.json').read_text())}
    assert set(representatives) == set(engineering) == set(reviewed)
    first = scene_geometry(request(next(iter(representatives.values()))))
    details = []
    for key, row in representatives.items():
        req = request(row)
        context = scene_geometry(req)
        actual_center, actual_hit = overlap(context, req)
        reused_center, reused_hit = overlap(first, req)
        details.append(dict(plane_id=key, branch=row['branch'], scene_sha256=req.scene_sha256,
            attached_sha256=context['attached_sha256'], world_sha256=context['world_sha256'],
            per_request_overlap=actual_hit, first_scene_overlap=reused_hit,
            engineering_overlap=engineering[key]['intersection_count'] > 0,
            reviewer_overlap=reviewed[key]['my_overlap'],
            engineering_center_error_m=float(np.linalg.norm(actual_center-engineering[key]['payload_center_world'])),
            reviewer_center_error_using_first_scene_m=float(np.linalg.norm(reused_center-reviewed[key]['my_center'])),
            geometry_reuse_center_delta_m=float(np.linalg.norm(actual_center-reused_center))))
    parity = []
    for row in rows:
        if row['mode'] != 'atlas' or row['wire_request_id'] in online_ids:
            continue
        extra = request(row)
        baseline = request(representatives[plane_id(row['wire_request_id'])])
        changes = []
        for field in extra.get_fields_and_field_types():
            if field in ('request_id', 'seed_joints'):
                continue
            if field == 'world_from_tool':
                same = geometry.pose_close(geometry.pose_of(extra.world_from_tool), geometry.pose_of(baseline.world_from_tool), 1e-12)
            else:
                same = np.array_equal(getattr(extra, field), getattr(baseline, field))
            if not same:
                changes.append(field)
        parity.append(dict(request_id=extra.request_id, plane_id=plane_id(extra.request_id), unexpected_field_differences=changes))
    output = dict(scope='Supplementary read-only input-binding audit, not a fourth evaluator run or new native call',
        synthetic_controls_passed=3, imported_geometry_sha256=sha(imported.read_bytes()),
        planes=len(details), per_request_overlaps=sum(r['per_request_overlap'] for r in details),
        first_scene_reuse_overlaps=sum(r['first_scene_overlap'] for r in details),
        corrected_vs_engineering_disagreements=sum(r['per_request_overlap'] != r['engineering_overlap'] for r in details),
        reproduced_reviewer_disagreements=sum(r['first_scene_overlap'] != r['reviewer_overlap'] for r in details),
        distinct_scenes=len(scenes), distinct_attached=len({v['attached_sha256'] for v in scenes.values()}),
        distinct_worlds=len({v['world_sha256'] for v in scenes.values()}),
        extra_seed_rows=len(parity), extra_seed_problem_mismatches=sum(bool(r['unexpected_field_differences']) for r in parity),
        stored_read_bytes=stored_read, decompressed_read_bytes=decompressed_read,
        elapsed_s=time.monotonic()-started, native_calls=0, details=details, extra_seed_parity=parity)
    with (OUT / 'bindings.json').open('x') as stream:
        json.dump(output, stream, indent=2)
    print(json.dumps({key:value for key,value in output.items() if key not in ('details','extra_seed_parity')}))


if __name__ == '__main__':
    main()
