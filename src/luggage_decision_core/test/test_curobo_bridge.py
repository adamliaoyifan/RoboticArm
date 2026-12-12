import gzip
import json
import os
from pathlib import Path
import shutil
import sys
import time

import numpy as np
import pytest
from luggage_msgs.srv import ValidateRouteV2
from rclpy.serialization import deserialize_message, serialize_message
from moveit_msgs.msg import PlanningScene

from luggage_decision_tools.core_client import CoreClient
from luggage_decision_tools.curobo_bridge import CuroboConfig, binding_sha256, load_motion_binding
from luggage_decision_tools.curobo_peer import BINDING_SHA, NATIVE_SHA, VerifiedPeer
from luggage_decision_tools.curobo_proposal import JOINTS, ProposalAdapter
from luggage_decision_tools.evidence import read_cdr, sha256


ROOT = Path('/home/adamliao/work/elfin_humble_ws')
EVIDENCE = ROOT / 'docs/status/evidence'
PEER = Path(os.environ.get('ELFIN_TEST_CUROBO_SOURCE',
            EVIDENCE / 'planning_cpp_joint_decision_mvp/20261212/dual_motion/attempt01/integrated/peer-snapshot'))
MODEL = EVIDENCE / 'planning_cpp_joint_decision_mvp/20261212/geometry_notes/dual_backend_1095_01/model1095'
SOURCE = EVIDENCE / 'planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision'
URDF = SOURCE / 'model.urdf'
SRDF = SOURCE / 'model.srdf'
OUTER = dict(request_id='offline', motion_binding_sha256=BINDING_SHA, model_sha256=NATIVE_SHA,
             motion_backend='curobo', boxes=[dict(id='box1', pickup_object_id='pickup_box')])


@pytest.fixture(scope='module')
def archive():
    raw = gzip.decompress((SOURCE / 'certificate_request.cdr.gz').read_bytes())
    return deserialize_message(raw, ValidateRouteV2.Request)


def frame(archive, phase):
    leg = archive.legs[0 if phase == 'align' else 3]
    scene = archive.load_state_scenes[leg.load_state_index]
    start, goal = [list(leg.knots.points[i].positions) for i in (0, -1)]
    guides = [list(leg.knots.points[i].positions) for i in (1, 2, 3)] if phase == 'carry' else []
    pose = dict(translation=[1., 2., 3.], quaternion_xyzw=[0., 0., 1., 0.])
    raw = serialize_message(scene)
    query = dict(version=1, request_id='offline', query_id=phase, phase=phase, joint_names=JOINTS,
                 model_sha256=NATIVE_SHA, motion_binding_sha256=BINDING_SHA,
                 start=start, goal=goal, guides=guides,
                 scene_sha256=sha256(raw), deadline_monotonic=time.monotonic()+10,
                 opening=dict(world_from_opening=pose, lower_uv=[-.4, -.6], upper_uv=[.4, .6]))
    return query, raw


def executable(path, source):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('#!/usr/bin/python3\n' + source)
    path.chmod(0o700)
    return path


CLI = """
import hashlib, json, os, socket, struct, sys
from pathlib import Path
model = hashlib.sha256(Path(sys.argv[1]).read_bytes()+Path(sys.argv[2]).read_bytes()).hexdigest()
print(json.dumps(dict(ready=True, model_sha256=model, fd='ELFIN_MOTION_FD' in os.environ)), flush=True)
for raw in sys.stdin:
    frame = json.loads(raw)
    channel = socket.socket(fileno=int(os.environ['ELFIN_MOTION_FD']))
    metadata = json.dumps(frame['query']).encode()
    scene = Path(frame['scene']).read_bytes()
    channel.sendall(struct.pack('!II', len(metadata), len(scene)) + metadata + scene)
    n, = struct.unpack('!I', channel.recv(4, socket.MSG_WAITALL))
    reply = json.loads(channel.recv(n, socket.MSG_WAITALL))
    assert reply['identity'] == hashlib.sha256(metadata+scene).hexdigest()
    channel.detach()
    print(json.dumps(reply), flush=True)
"""

WORKER = """
import json, os, runpy, sys, time
attached_model = runpy.run_path(sys.argv[-3])['_attached_model']
out = os.fdopen(int(sys.argv[-1]), 'w')
for line in sys.stdin:
    request = json.loads(line)
    model, info = attached_model(request)
    kind = os.environ['TEST_WORKER']
    if kind == 'hang':
        time.sleep(60)
    marks = [dict(positions=request[name], velocities=[0.]*6, accelerations=[0.]*6,
                  time_from_start_ns=i) for i, name in enumerate(['start','goal'])]
    ignore = model['robot_cfg']['kinematics']['self_collision_ignore']
    result = dict(identity='stale' if kind=='stale' else request['identity'],
                  joint_names=request['joint_names'], success=kind!='deny', ignore=ignore,
                  reason='denied', points=[] if kind=='deny' else marks)
    print(json.dumps(result), file=out, flush=True)
"""


def client(tmp_path, monkeypatch, kind):
    executable(tmp_path / 'luggage_decision_core/lib/luggage_decision_core/decision_core_cli', CLI)
    monkeypatch.setenv('TEST_WORKER', kind)
    config = CuroboConfig(PEER, MODEL / 's20.yml', executable(tmp_path / 'cpu', WORKER)) if kind else None
    return CoreClient(tmp_path, tmp_path / 'core', urdf=URDF, srdf=SRDF, curobo=config)


def send(core, archive, phase, seconds=5.):
    query, raw = frame(archive, phase)
    query['deadline_monotonic'] = time.monotonic() + seconds
    path = core.folder / (phase + '.cdr')
    path.write_bytes(raw)
    return core.call(dict(**OUTER, query=query, scene=str(path))), query


def test_default_closes_inherited_fd(tmp_path, monkeypatch):
    monkeypatch.setenv('ELFIN_MOTION_FD', '123')
    with client(tmp_path, monkeypatch, '') as core:
        assert not core.ready['fd'] and not (core.folder / 'motion').exists()


def test_real_peer_socket_paths_and_isolation(tmp_path, monkeypatch, archive):
    from luggage_planning.joint_operation import tool_arm_acm_policy as policy
    before = list(sys.path)
    with client(tmp_path, monkeypatch, 'ok') as core:
        folder = core.folder / 'motion'
        core.motion.check_static_runtime()
        probe = json.loads((folder / 'startup_query.json').read_text())
        assert list(probe['world']['cuboid']) == ['warmup_marker']
        assert probe['payload'] is None and probe['phase'] == 'align'
        assert 'request_id' not in probe and not list(folder.glob('query-*'))
        assert core.motion_binding_sha256 == BINDING_SHA == binding_sha256(core.motion_binding)
        assert core.motion_binding['sphere_count'] == 1095
        for seq, phase in enumerate(('align', 'carry'), 1):
            response, query = send(core, archive, phase)
            assert response['success']
            assert response['positions'] == [query['start'], *query['guides'][::2], query['goal']]
            audit = folder / f'query-{seq:05d}'
            stored = read_cdr(folder / 'scenes', json.loads((audit / 'scene.json').read_text()))
            assert stored == (core.folder / (phase + '.cdr')).read_bytes()
            worker = json.loads((audit / 'request.json').read_text())
            assert response['identity'] == worker['identity']
            assert worker['allowed_world_contacts'] == [['elfin_base', 'robot_pedestal']]
            answers = [audit] if phase == 'align' else [audit / f'section-{n}' for n in range(3)]
            replies = [json.loads((part / 'worker.json').read_text()) for part in answers]
            assert len({r['identity'] for r in replies}) == len(answers)
            if phase == 'carry':
                parts = [dict(worker, **json.loads((part / 'request_delta.json').read_text())) for part in answers]
                assert [p['identity'] for p in parts] == [r['identity'] for r in replies]
                assert [parts[0]['start'], *(p['goal'] for p in parts)] == response['positions']
                assert parts[1]['guide_seeds'] == [query['guides']]
                assert all(p['world'] == worker['world'] for p in parts)
            ignored = replies[0]['ignore']
            assert all(row['ignore'] == ignored for row in replies)
            for tool in policy.TOOL_COLLISION_LINKS:
                for arm in policy.MOVING_ARM_COLLISION_LINKS:
                    assert tool not in ignored.get(arm, []) and arm not in ignored.get(tool, [])
            if phase == 'align':
                assert worker['payload'] is None and 'pickup_box' in worker['world']['cuboid']
                assert 'opening_section' not in worker and 'guide_seeds' not in worker
            else:
                assert worker['payload']['id'] == 'pickup_box' and 'pickup_box' not in worker['world']['cuboid']
                assert worker['guide_seeds'] == [[query['start'], *query['guides'], query['goal']]]
                assert worker['use_upright_roadmap']
                section = worker['opening_section']
                np.testing.assert_allclose(section['origin_base'], [-1.4, 1.441, 2.14], atol=3e-5)
                np.testing.assert_allclose(section['axes_base'], [[0,1,0],[-1,0,0],[0,0,1]], atol=1e-5)
    assert sys.path == before and 'luggage_planning.joint_operation.curobo_port' not in sys.modules
    assert json.loads((folder / 'teardown.json').read_text())['exit_code'] is not None


@pytest.mark.parametrize('kind', ['stale', 'hang', 'deny'])
def test_worker_refusal_and_retirement(tmp_path, monkeypatch, archive, kind):
    with client(tmp_path, monkeypatch, kind) as core:
        folder = core.folder / 'motion'
        if kind == 'deny':
            with pytest.raises(RuntimeError, match='CUDA_STATIC_PROBE_FAILED'):
                core.motion.check_static_runtime()
            reply, _ = send(core, archive, 'align')
            assert not reply['success'] and reply['joint_names'] == JOINTS and reply['positions'] == []
        else:
            reason = 'CUROBO_STALE_RESPONSE' if kind == 'stale' else 'CUROBO_DEADLINE'
            with pytest.raises(RuntimeError, match=reason):
                send(core, archive, 'align', 1.5)
            assert (folder / 'query-00001/request.json').exists()
            assert (folder / 'query-00001/failure.json').exists()
            assert (folder / 'teardown.json').exists() and core.process.poll() is not None
    with pytest.raises(ProcessLookupError):
        os.kill(json.loads((folder / 'binding.json').read_text())['worker_pid'], 0)


def test_source_and_asset_drift_before_execution(tmp_path):
    assert binding_sha256(load_motion_binding(PEER, MODEL/'s20.yml', URDF)) == BINDING_SHA
    target = Path('src/luggage_planning/luggage_planning/joint_operation')
    shutil.copytree(PEER/target, tmp_path/target, ignore=shutil.ignore_patterns('__pycache__'))
    (tmp_path/target/'curobo_port.py').write_text("raise AssertionError('must never execute')")
    with pytest.raises(ValueError, match='SOURCE_DRIFT'):
        load_motion_binding(tmp_path, MODEL/'s20.yml', URDF)
    shutil.copytree(MODEL, tmp_path/'assets')
    (tmp_path/'assets/spheres.yml').write_text('invalid')
    with pytest.raises(ValueError, match='ASSETS_DRIFT'):
        load_motion_binding(PEER, tmp_path/'assets/s20.yml', URDF)


@pytest.fixture(scope='module')
def adapter(tmp_path_factory):
    peer = VerifiedPeer(PEER, MODEL/'s20.yml', URDF, tmp_path_factory.mktemp('verified'))
    return ProposalAdapter(peer)


def test_query_rejects_wrong_binding_limits_and_replay(archive, adapter):
    query, raw = frame(archive, 'align')
    changes = [dict(model_sha256='0'*64), dict(motion_binding_sha256='1'*64),
               dict(scene_sha256=''), dict(phase='lift'), dict(version=True),
               dict(start=[True]*6), dict(goal=[7.]*6), dict(joint_names=JOINTS[::-1])]
    for index, update in enumerate(changes):
        with pytest.raises(ValueError):
            adapter.request(json.dumps({**query, **update, 'query_id': str(index)}).encode(), raw, 'test', OUTER)
    adapter.request(json.dumps(query).encode(), raw, 'test', OUTER)
    with pytest.raises(ValueError, match='INVALID_QUERY'):
        adapter.request(json.dumps(query).encode(), raw, 'test', OUTER)


def test_scene_rejects_forbidden_contacts_and_touch(archive, adapter):
    query, source = frame(archive, 'carry')
    for kind in ('acm', 'touch'):
        scene = deserialize_message(source, PlanningScene)
        if kind == 'acm':
            acm = scene.allowed_collision_matrix
            acm.entry_values[acm.entry_names.index('suction_panel')].enabled[
                acm.entry_names.index('elfin_link4')] = True
            expected = 'TOOL_ARM_ACM_EXEMPTION_FORBIDDEN'
        else:
            scene.robot_state.attached_collision_objects[0].touch_links.append('elfin_link1')
            expected = 'INVALID_PAYLOAD'
        raw = serialize_message(scene)
        query.update(scene_sha256=sha256(raw), query_id=kind)
        with pytest.raises(ValueError, match=expected):
            adapter.request(json.dumps(query).encode(), raw, 'test', OUTER)


def test_invalid_timing_or_changed_winding_is_not_a_proposal(archive, adapter):
    query, _ = frame(archive, 'align')
    query['identity'] = 'test'
    for target in ('time', 'winding', 'limit', 'order'):
        points = [dict(positions=list(query[key]), velocities=[0.]*6, accelerations=[0.]*6,
                       time_from_start_ns=i) for i, key in enumerate(('start', 'goal'))]
        result = dict(identity='test', success=True, joint_names=JOINTS, points=points, reason='ok')
        if target == 'time':
            points[-1]['time_from_start_ns'] = 0
        if target == 'winding':
            points[-1]['positions'][3] -= 2*np.pi
        if target == 'limit':
            points.insert(1, dict(points[0], positions=[7.]*6, time_from_start_ns=1))
            points[-1]['time_from_start_ns'] = 2
        if target == 'order':
            result['joint_names'] = JOINTS[::-1]
        with pytest.raises(ValueError):
            adapter.response(query, result)
