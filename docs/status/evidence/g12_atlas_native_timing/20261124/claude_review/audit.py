#!/usr/bin/env python3
"""G12-ATLAS-OFFLINE-REVIEW independent streaming decoder (D1-D5).

Read-only. Decodes the frozen 964 gen2 CDR pairs + 1 prior pair, verifies
identity/parity/verdict/timing claims against raw bytes, reproduces the
D4 payload/voxel SAT with an independently implemented 15-axis test, and
emits summary.json + pairs_index.jsonl. No service, node, build or sim.
"""
import gzip, hashlib, json, resource, time
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import RefineSnapshotToolTargetV2 as R
from moveit_msgs.msg import PlanningScene
from luggage_planning.joint_operation.certification import EndpointModel

WS = Path('/home/adamliao/work/elfin_humble_ws')
E = WS / 'docs/status/evidence/g12_atlas_native_timing/20261124'
OLD = WS / 'docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1'
GEN1 = WS / 'docs/status/evidence/g12_atlas_binding_repair/20261124'
WALL_CAP, READ_CAP = 1800., 12 * 1024**3
T0 = time.monotonic()
READ_BYTES = [0]


def budget(n=0):
    READ_BYTES[0] += n
    if time.monotonic() - T0 > WALL_CAP: raise SystemExit('WALL_CAP')
    if READ_BYTES[0] > READ_CAP: raise SystemExit('READ_CAP')


def sha(b): return hashlib.sha256(b).hexdigest()


def read_pair(folder, name, cls, expect_stored, expect_raw):
    raw_gz = (folder / name).read_bytes(); budget(len(raw_gz))
    if expect_stored is not None:
        assert sha(raw_gz) == expect_stored, 'stored sha mismatch ' + name
    wire = gzip.decompress(raw_gz); budget(len(wire))
    if expect_raw is not None:
        assert sha(wire) == expect_raw, 'raw sha mismatch ' + name
    return deserialize_message(wire, cls)


def pose_of(p):
    return (p.position.x, p.position.y, p.position.z,
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)


def pose_close(a, b, tol):
    ang = (Rotation.from_quat(a[3:]).inv() * Rotation.from_quat(b[3:])).magnitude()
    return np.linalg.norm(np.asarray(a[:3]) - np.asarray(b[:3])) <= tol and ang <= tol


def my_sat_overlap(c1, R1, h1, c2, R2, h2):
    """Independent 15-axis separating-axis test for two oriented boxes."""
    for M in (R1, R2):
        for i in range(3):
            axis = M[:, i]
            L = h1 @ np.abs(R1.T @ axis) + h2 @ np.abs(R2.T @ axis)
            if abs((c1 - c2) @ axis) > L: return False
    for i in range(3):
        for j in range(3):
            axis = np.cross(R1[:, i], R2[:, j])
            n = np.linalg.norm(axis)
            if n < 1e-12: continue
            axis /= n
            L = h1 @ np.abs(R1.T @ axis) + h2 @ np.abs(R2.T @ axis)
            if abs((c1 - c2) @ axis) > L: return False
    return True


def compose7(a7, b7):
    from luggage_planning.placement_prior.contracts import Transform
    c = Transform(a7[:3], a7[3:]).compose(Transform(b7[:3], b7[3:]))
    return tuple(c.translation), tuple(c.quaternion_xyzw)


IDENT7 = (0., 0., 0., 0., 0., 0., 1.)


def box_of(obj, parent7):
    assert len(obj.primitives) == len(obj.primitive_poses) == 1 and not obj.meshes
    assert obj.primitives[0].type == 1  # SolidPrimitive.BOX
    op = pose_of(obj.pose)
    p7 = op if any(op) else IDENT7
    ctr, quat = compose7(parent7, p7)
    ctr, quat = compose7(ctr + quat, pose_of(obj.primitive_poses[0]))
    return np.asarray(ctr), Rotation.from_quat(quat).as_matrix(), np.asarray(obj.primitives[0].dimensions) / 2.


def main():
    bundle_raw = (E / 'offline_review_bundle.json').read_bytes(); budget(len(bundle_raw))
    bundle = json.loads(bundle_raw)
    out = {'input_identity': dict(
        bundle_sha256=sha(bundle_raw), product_revision=bundle['product_revision'],
        plan_revision=bundle['plan_revision'], protected_count=bundle['protected_count'],
        live_authorized=bundle['live_authorized'], native_rpc_allowed=bundle['native_rpc_allowed'])}

    idx_rows = [json.loads(x) for x in (E / 'native_call_index.jsonl').read_text().splitlines()]
    summary = json.loads((E / 'carry_native01/summary.json').read_text())
    rec = {r['file']: r for r in summary['records']}
    budget(200000)

    folder = E / 'carry_native01'
    progress = (E / 'claude_review/progress.jsonl').open('w')
    pairs_stream = (E / 'claude_review/pairs_index.jsonl').open('w')
    def stage(name, payload):
        progress.write(json.dumps(dict(stage=name, t=round(time.monotonic() - T0, 2),
                                       payload=payload), default=str) + '\n'); progress.flush()
    pair_index, mode_counts, scene_shas, model_shas = [], Counter(), set(), set()
    reasons, completes, successes, terminal_stages = Counter(), Counter(), Counter(), Counter()
    online_rows, atlas_by_rid = {}, {}
    checked_min = checked_max = None
    elapsed_min = elapsed_max = None
    timing_sum_violations = []
    seed_absmax = defaultdict(float)
    for row in idx_rows:
        rr = rec[row['request_file']]
        req = read_pair(folder, row['request_file'], R.Request, rr['stored_sha256'], rr['sha256'])
        vr = rec[row['response_file']]
        rsp = read_pair(folder, row['response_file'], R.Response, vr['stored_sha256'], vr['sha256'])
        for k in ('request_id', 'snapshot_id', 'model_sha256', 'scene_sha256'):
            assert getattr(req, k) == getattr(rsp, k), (row['call_index'], k)
        assert req.request_id == row['wire_request_id']
        assert sha(bytes(req.scene_cdr)) == req.scene_sha256
        assert np.isfinite(req.budget_s) and req.budget_s > 0
        tgt = pose_of(req.world_from_tool); seed = tuple(req.seed_joints)
        assert all(np.isfinite(seed)) and all(np.isfinite(tgt))
        mode_counts[row['mode']] += 1
        scene_shas.add(req.scene_sha256); model_shas.add(req.model_sha256)
        reasons[(row['mode'], rsp.reason)] += 1
        completes[(row['mode'], rsp.complete)] += 1
        successes[(row['mode'], rsp.success)] += 1
        seed_absmax[row['mode']] = max(seed_absmax[row['mode']], max(abs(s) for s in seed))
        d = json.loads(rsp.diagnostics_json)
        ts = d.get('timings_s', {})
        assert all(np.isfinite(v) and v >= 0 for v in ts.values()), (row['call_index'], ts)
        if rsp.complete and rsp.success and sum(ts.values()) > rsp.elapsed_s + 1e-5:
            timing_sum_violations.append((row['call_index'], sum(ts.values()), rsp.elapsed_s))
        if 'terminal_stage' in d: terminal_stages[d['terminal_stage']] += 1
        if row['mode'] != 'control':
            checked_min = rsp.checked_states if checked_min is None else min(checked_min, rsp.checked_states)
            checked_max = rsp.checked_states if checked_max is None else max(checked_max, rsp.checked_states)
            elapsed_min = rsp.elapsed_s if elapsed_min is None else min(elapsed_min, rsp.elapsed_s)
            elapsed_max = rsp.elapsed_s if elapsed_max is None else max(elapsed_max, rsp.elapsed_s)
        if row['mode'] == 'online':
            online_rows[row['wire_request_id']] = (tgt, seed, req.scene_sha256, req.budget_s)
        if row['mode'] == 'atlas':
            atlas_by_rid[row['wire_request_id']] = (tgt, seed, req.scene_sha256, req.budget_s)
        pair_index.append(dict(call_index=row['call_index'], mode=row['mode'], branch=row['branch'],
                               wire_request_id=row['wire_request_id'], complete=rsp.complete, success=rsp.success,
                               reason=rsp.reason, checked_states=rsp.checked_states, elapsed_s=rsp.elapsed_s,
                               timings_s=ts, terminal_stage=d.get('terminal_stage'), budget_s=req.budget_s,
                               scene_sha256=req.scene_sha256, target_hash=sha(repr(tgt).encode())[:16],
                               seed_hash=sha(repr(seed).encode())[:16]))
        pairs_stream.write(json.dumps(pair_index[-1]) + '\n')
        budget()
    pairs_stream.flush()
    stage('streaming_complete', dict(pairs=len(pair_index), modes=dict(mode_counts),
                                     checked_states_range=[checked_min, checked_max],
                                     native_elapsed_range=[elapsed_min, elapsed_max],
                                     reasons={f'{k[0]}:{k[1]}': v for k, v in sorted(reasons.items())},
                                     completes={f'{k[0]}:{k[1]}': v for k, v in sorted(completes.items())},
                                     successes={f'{k[0]}:{k[1]}': v for k, v in sorted(successes.items())},
                                     terminal_stages=dict(terminal_stages),
                                     timing_sum_violation_count=len(timing_sum_violations),
                                     distinct_scene_sha=len(scene_shas), distinct_model_sha=len(model_shas)))
    assert len({(r['mode'], r['branch'], r['wire_request_id']) for r in idx_rows}) == len(idx_rows)
    assert mode_counts == Counter({'atlas': 576, 'online': 384, 'control': 4}), dict(mode_counts)

    # ---------- D1 controls ----------
    pair_map = {r['wire_request_id']: r for r in idx_rows if r['mode'] == 'control'}
    d1 = {}
    for wire, label in (('g12-control-known-local-place-entry', 'cold'),
                        ('g12-control-warm-known-local-place-entry', 'warm'),
                        ('g12-control-limit', 'limit_negative'),
                        ('g12-control-collision', 'collision_negative')):
        row = pair_map[wire]
        req = read_pair(folder, row['request_file'], R.Request,
                        rec[row['request_file']]['stored_sha256'], rec[row['request_file']]['sha256'])
        rsp = read_pair(folder, row['response_file'], R.Response,
                        rec[row['response_file']]['stored_sha256'], rec[row['response_file']]['sha256'])
        d = json.loads(rsp.diagnostics_json)
        d1[label] = dict(complete=rsp.complete, success=rsp.success, reason=rsp.reason,
                         checked_states=rsp.checked_states, elapsed_s=rsp.elapsed_s,
                         timings_s=d.get('timings_s'), terminal_stage=d.get('terminal_stage'),
                         request_id=req.request_id, budget_s=req.budget_s,
                         snapshot_id=req.snapshot_id, model_sha256=req.model_sha256,
                         scene_sha256=req.scene_sha256, seed=list(req.seed_joints))
    cold_req = read_pair(folder, pair_map['g12-control-known-local-place-entry']['request_file'],
                         R.Request, None, None)
    warm_req = read_pair(folder, pair_map['g12-control-warm-known-local-place-entry']['request_file'],
                         R.Request, None, None)
    def differs(k):
        a, b = getattr(cold_req, k), getattr(warm_req, k)
        try:
            return not (a == b)
        except ValueError:
            return not bool((np.asarray(a) == np.asarray(b)).all())
    diff = [k for k in ('snapshot_id', 'model_sha256', 'scene_sha256', 'scene_cdr', 'world_from_tool',
                        'seed_joints', 'pickup_departure', 'support_payload_id', 'budget_s')
            if differs(k)]
    d1['cold_warm_identical_except_request_id'] = (diff == [])
    d1['cold_warm_field_diffs'] = diff
    assert d1['limit_negative']['seed'] == [100.] * 6
    crow = pair_map['g12-control-collision']
    creq = read_pair(folder, crow['request_file'], R.Request, None, None)
    cscene = deserialize_message(bytes(creq.scene_cdr), PlanningScene); budget(len(creq.scene_cdr))
    inj = [o for o in cscene.world.collision_objects if o.id == 'g12-control-solid-obstacle']
    crsp = read_pair(folder, crow['response_file'], R.Response, None, None)
    d1['collision_injected_object'] = dict(
        present=bool(inj), dims=list(inj[0].primitives[0].dimensions) if inj else None,
        at_target=bool(pose_close(pose_of(inj[0].primitive_poses[0]), pose_of(creq.world_from_tool), 1e-9)) if inj else None,
        diagnostics_names_obstacle=('g12-control-solid-obstacle' in crsp.diagnostics_json))
    xml = (OLD / 'runtime/robot.urdf').read_text(); budget(len(xml))
    srdf = (OLD / 'runtime/robot.srdf').read_text(); budget(len(srdf))
    model = EndpointModel(xml, srdf, position_tolerance_m=.002, orientation_tolerance_rad=.02)
    warm_rsp = read_pair(folder, pair_map['g12-control-warm-known-local-place-entry']['response_file'],
                         R.Response, None, None)
    fk = model.urdf.tcp(list(warm_rsp.joints), model.path)
    wtarget = pose_of(warm_req.world_from_tool)
    pos_err = float(np.linalg.norm(fk[:3, 3] - np.asarray(wtarget[:3])))
    ang_err = float((Rotation.from_matrix(fk[:3, :3].T @ Rotation.from_quat(wtarget[3:]).as_matrix())).magnitude())
    d1['warm_fk_agreement'] = dict(position_error_m=pos_err, angle_error_rad=ang_err,
                                   within_native_tolerance=bool(pos_err <= 1e-4 and ang_err <= 1e-3))
    pr_names = sorted(p.name for p in (GEN1 / 'carry_native01').glob('*_ik_*.cdr.gz'))
    preq = read_pair(GEN1 / 'carry_native01', pr_names[0], R.Request, None, None)
    prsp = read_pair(GEN1 / 'carry_native01', pr_names[1], R.Response, None, None)
    pd = json.loads(prsp.diagnostics_json)
    d1['prior_gen1_pair'] = dict(files=pr_names, complete=prsp.complete, success=prsp.success,
                                 reason=prsp.reason, checked_states=prsp.checked_states,
                                 elapsed_s=prsp.elapsed_s, timings_s=pd.get('timings_s'),
                                 request_id=preq.request_id, budget_s=preq.budget_s)
    out['warm_method_controls'] = d1
    stage('d1_complete', {k: v for k, v in d1.items() if k in (
        'cold', 'warm', 'limit_negative', 'collision_negative', 'prior_gen1_pair',
        'cold_warm_identical_except_request_id', 'warm_fk_agreement')})

    # ---------- D2 parity vs archived typed inputs ----------
    ar = {}
    for line in (OLD / 'runtime/prepare/boundaries.jsonl').read_text().splitlines():
        r = json.loads(line)
        if r['boundary'] != 'aperture_ik_request': continue
        raw_gz = (OLD / 'runtime/prepare' / r['file']).read_bytes(); budget(len(raw_gz))
        wire = gzip.decompress(raw_gz); budget(len(wire))
        m = deserialize_message(wire, R.Request)
        ar[m.request_id] = (pose_of(m.world_from_tool), tuple(m.seed_joints),
                            m.scene_sha256, m.budget_s, m.model_sha256, m.snapshot_id)
    parity = dict(archived_aperture_requests=len(ar), archived_expected=384,
                  archived_count_matches=(len(ar) == 384), online_matching=0,
                  online_seed_target_mismatch=[], online_scene_budget_mismatch=[],
                  atlas_target_scene_budget_mismatch=[], atlas_seed_overlap_with_online=0,
                  extra_seed_rows=0, atlas_rid_superset=None)
    for rid, (tgt, seed, ssha, bud) in online_rows.items():
        a = ar.get(rid)
        if a is None:
            parity['online_seed_target_mismatch'].append(rid); continue
        if not pose_close(tgt, a[0], 1e-12) or not np.allclose(seed, a[1], rtol=0., atol=1e-12):
            parity['online_seed_target_mismatch'].append(rid)
        elif ssha != a[2] or bud != a[3]:
            parity['online_scene_budget_mismatch'].append(rid)
        else:
            parity['online_matching'] += 1
    for rid, (tgt, seed, ssha, bud) in atlas_by_rid.items():
        o = online_rows.get(rid)
        if o is None: continue
        if not pose_close(tgt, o[0], 0.) or ssha != o[2] or bud != o[3]:
            parity['atlas_target_scene_budget_mismatch'].append(rid)
        if seed == o[1]: parity['atlas_seed_overlap_with_online'] += 1
    rid_online, rid_atlas = set(online_rows), set(atlas_by_rid)
    parity['atlas_rid_superset'] = bool(rid_atlas >= rid_online)
    parity['extra_seed_rows'] = len(rid_atlas - rid_online)
    out['raw_replay_parity'] = parity
    stage('d2_parity_complete', parity)
    out['identity_uniformity'] = dict(
        distinct_scene_sha=len(scene_shas), distinct_model_sha=len(model_shas),
        seed_absmax={k: float(v) for k, v in seed_absmax.items()},
        checked_states_range=[checked_min, checked_max],
        native_elapsed_range=[elapsed_min, elapsed_max],
        reasons={f'{k[0]}:{k[1]}': v for k, v in sorted(reasons.items())},
        completes={f'{k[0]}:{k[1]}': v for k, v in sorted(completes.items())},
        successes={f'{k[0]}:{k[1]}': v for k, v in sorted(successes.items())},
        terminal_stages=dict(terminal_stages),
        timing_sum_violation_count=len(timing_sum_violations),
        timing_sum_violations=timing_sum_violations[:8])

    # ---------- D4 independent SAT ----------
    any_req = read_pair(folder, idx_rows[8]['request_file'], R.Request, None, None)
    scene = deserialize_message(bytes(any_req.scene_cdr), PlanningScene); budget(len(any_req.scene_cdr))
    attached = scene.robot_state.attached_collision_objects
    assert len(attached) == 1
    assert attached[0].link_name == attached[0].object.header.frame_id == 'suction_contact_frame'
    voxels, skipped_frames = [], Counter()
    for obj in scene.world.collision_objects:
        if not obj.id.startswith('placement-prior-occ-voxel-'): continue
        if obj.header.frame_id != 'world':
            skipped_frames[obj.header.frame_id] += 1
            continue
        voxels.append(box_of(obj, IDENT7))
    assert voxels, 'no world-frame voxel boxes found'
    vcenters = np.array([v[0] for v in voxels])
    vext = np.array([np.abs(v[1]) @ v[2] for v in voxels])
    seen, d4_rows = set(), []
    for rid in ar:
        prefix = rid.split(':aperture:')[0] + ':aperture:' + ':'.join(rid.split(':aperture:')[1].split(':')[:2])
        if prefix in seen: continue
        seen.add(prefix)
        c1, R1, h1 = box_of(attached[0].object, ar[rid][0])
        broad = np.all(np.abs(vcenters - c1) <= vext + np.abs(R1) @ h1 + 1e-12, axis=1)
        hits = [i for i in range(len(voxels)) if broad[i] and my_sat_overlap(c1, R1, h1, *voxels[i])]
        robust = [i for i in hits if my_sat_overlap(c1, R1, h1 - 1e-6, voxels[i][0], voxels[i][1], voxels[i][2] - 1e-6)]
        d4_rows.append(dict(prefix=prefix[-60:], overlap=bool(hits), robust=bool(robust)))
    overlaps = sum(1 for r in d4_rows if r['overlap'])
    robusts = sum(1 for r in d4_rows if r['robust'])
    out['collision_claim_scope'] = dict(
        method='independent 15-axis SAT (own implementation); payload=attached box at archived '
               'plane target; obstacles=placement-prior-occ-voxel-* world boxes of the shared carry scene',
        distinct_targets=len(d4_rows), payload_voxel_overlaps=overlaps,
        robust_at_1um_shrink=robusts, engineering_claim=112, agreement=bool(overlaps == 112),
        scope_note='payload-vs-conservative-voxel subset only; box-clear targets are NOT arm/route witnesses',
        voxel_count=len(voxels), skipped_voxel_frames=dict(skipped_frames))
    (E / 'claude_review/d4_targets.json').write_text(json.dumps(d4_rows, indent=0))
    stage('d4_complete', dict(distinct_targets=len(d4_rows), payload_voxel_overlaps=overlaps,
                              robust_at_1um_shrink=robusts, engineering_claim=112))

    # ---------- D5 resources/closure ----------
    files = sorted(p for p in folder.iterdir() if p.is_file())
    native_bytes = sum(p.stat().st_size for p in files)
    out['product_and_live'] = dict(
        product_verdict='not_evaluated', live='not_authorized',
        note='offline finite review only; no live release created; historical verdicts unchanged')
    out['task_execution'] = dict(
        wall_s=round(time.monotonic() - T0, 3), aggregate_read_bytes=READ_BYTES[0],
        peak_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss * 1024,
        index_rows=len(idx_rows), pairs_decoded=len(pair_index), total_with_prior=len(idx_rows) + 1,
        ik_cap=1024, connection_files=sum(1 for p in files if '_connection_' in p.name),
        summary_execution=summary.get('execution'), comparison_complete=summary.get('comparison_complete'),
        run_wall_s=summary.get('elapsed_s'), prior_wall_s=summary.get('prior_wall_s'),
        wall_total_s=(summary.get('elapsed_s') or 0) + (summary.get('prior_wall_s') or 0),
        native_artifact_bytes=native_bytes,
        prior_artifact_bytes=summary.get('counts', {}).get('prior_artifact_bytes'),
        teardown_exit_codes=summary.get('teardown_exit_codes'),
        counts=summary.get('counts'),
        units=[dict(mode=u['mode'], branch=u['branch'], complete=u.get('complete'),
                    success=u.get('success'), reason=u.get('reason'), ik_calls=len(u['ik']))
               for u in summary['units']],
        subprocesses_spawned=0)
    (E / 'claude_review/summary.json').write_text(json.dumps(out, indent=1))
    pairs_stream.close(); progress.write(json.dumps(dict(stage='done')) + '\n'); progress.close()
    print(json.dumps(dict(pairs=len(pair_index), modes=dict(mode_counts),
                          cold=dict(reason=d1['cold']['reason'], elapsed=d1['cold']['elapsed_s'],
                                    timings=d1['cold']['timings_s']),
                          warm_fk=d1['warm_fk_agreement'],
                          cold_warm_identical=d1['cold_warm_identical_except_request_id'],
                          parity={k: (v if not isinstance(v, list) else len(v)) for k, v in parity.items()},
                          reasons=out['identity_uniformity']['reasons'],
                          d4=dict(targets=len(d4_rows), overlaps=overlaps, robust=robusts),
                          resources=out['task_execution']['wall_s']), indent=1)[:2400])


if __name__ == '__main__':
    main()
