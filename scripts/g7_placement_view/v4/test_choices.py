"""Session tests with an injected sensor and a counting solver, using the real Unix bridge."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from dataclasses import replace
from hashlib import sha256
import json
import os
from pathlib import Path
from threading import Barrier, Event, Lock
from time import monotonic_ns
from types import SimpleNamespace as Row

import pytest
from fixture import CONFIRMED, capture, click, confirm, observed
from luggage_mapping.source import OperationMapSource
from luggage_msgs.msg import StudyResult, YoloBox, YoloDetections
from luggage_msgs.srv import PrepareStudyCandidate
from luggage_planning.deploy.study_session import StudySession
from luggage_planning.placement_prior.snapshot import proposal_scene_hash
from moveit_msgs.msg import PlanningScene
from packing_review.study_dashboard import Dashboard
from packing_review.study_web import LocalWeb, serve
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, JointState
from study_capture import OPERATION_JOINTS, StudyCapture, unique_sources
from study_frames import FrameStream
from exercise import commands, completed, exercise, measure


def digest(value):
    return sha256(value.encode()).hexdigest()


class Sensor(StudyCapture):
    """Use the production recapture, evidence writes, guards and dispatch with injected ports."""

    def __init__(self, folder, monkeypatch):
        self.folder = folder
        self._arrival = ExitStack()
        self._executor = Lock()
        self._current = observed()
        self._last_clock = self._joint_stamp = CONFIRMED
        self._selectable = monotonic_ns()
        self._trace = folder/'arrival.jsonl'
        self.args = Row(service_timeout_s=20)
        self.anchor = (CONFIRMED, [0.]*6)
        self.scan = Row(owner_id='world', calibration_sha256='a')
        source = OperationMapSource('test', 'grid', '2', 1, 1, 1, 'c'*64, 'ros', 1, 'e'*64)
        self.captured = self.latest = Row(source=source)
        self.scene = PlanningScene()
        self._scene = proposal_scene_hash(self.scene)
        node = Row(get_publishers_info_by_topic=lambda topic: [Row(node_name='source', endpoint_gid=[1])])
        self.sources = unique_sources(node)
        node.create_subscription = lambda *args: None
        self.stream = FrameStream(node, Row(image_size=(8, 8), bbox=(0, 0, 8, 8)), 'world', self._emit)
        self.profile = Row(model=None)
        self.initial = self.transform = None
        self._configuration = lambda deadline: self.transform
        self.stamp = CONFIRMED
        self.ports = Row(now=lambda: self.stamp, node=node, receipts=[], joints=[],
                         scene=lambda deadline: self.scene, executor=Row(spin_once=lambda **kw: None),
                         identity=lambda deadline: ('world', 'a', Row(state='VALID', generation=1)),
                         arrival=Row(require_owner=lambda: None), capture=lambda *a: self.latest)
        self.ports.arrival.wait = self.advance
        self.ports.arrival.guard = lambda *args: None
        self.ports.pickup = Row(bind=lambda *args: dict(pickup_stamp_ns=self.stamp))
        self.ports.measured_box = lambda *args: (self.current.detection, self.current.domain)
        self.ports.measured_joints = lambda: ((self.stamp, self.current.robot_joints), [self.anchor])
        self.ports.rpc = None
        monkeypatch.setattr('study_capture.contact_policy_hash', lambda model: 'c'*64)
        monkeypatch.setattr('study_capture.retain_suction', self.binding)
        self.session = StudySession(self._read, self._recapture, self._dispatch, self.ports.now,
                                    timeout_ns=300*10**9, steady_ns=lambda: monotonic_ns()+self.elapsed)
        self.elapsed = 0
        self.samples, self.calls = [], []
        self.started, self.release = Event(), Event()
        self.release.set()
        self.fresh = None
        self.failure = ''

    def advance(self, ports, deadline, after_ns):
        self.stamp = after_ns+200_000_000
        self.current = capture('sensor', self.stamp-1, 0)
        h = self.current.detection.header
        self.stream.rgb.append(Image(header=h, encoding='rgb8', width=8, height=8, step=24,
                                     data=bytes(8*8*3)))
        self.stream.depth.append(Image(header=h, encoding='16UC1', width=8, height=8, step=16,
                                       data=bytes([1])*8*8*2))
        self.stream.receive(YoloDetections(
            header=h, instance_id='synthetic-arrival', generation=3, frame_seq=len(self.samples),
            image_width=8, image_height=8, detections=[YoloBox(bbox=[1, 1, 6, 6])]))
        ports.joints.append(JointState(header=h, name=list(OPERATION_JOINTS), position=[0.]*6))

    def binding(self, rpc, request, *args, **kwargs):
        self.samples.append(request)
        return capture(request, self.stamp-1, 0).suction

    def _submit(self, wire):
        name = wire.request_id
        self.calls.append(name)
        with (self.folder/'calls.csv').open('a') as file:
            print(name, monotonic_ns(), sep=',', file=file)
        directory = self.folder/digest(wire.session_id)
        data = dict(session_id=wire.session_id, version=wire.version, request_id=name,
                    face_id=wire.selected.face_id, mask_sha256=wire.selected.mask_sha256)
        if isinstance(wire, PrepareStudyCandidate.Request):
            self.started.set()
            directory = directory/'requests'/digest(name)
            directory.mkdir(parents=True)
            names = ['align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat']
            data.update(catalog_id=wire.catalog_id, placement_id=wire.placement_id,
                        diagnostic=self.failure or 'STUDY_CANDIDATE_VERIFIED',
                        path=[dict(name=n, points=[[0., 1., 2.], [1., 2., 3.]], joints=[1, 2]) for n in names],
                        production_reason='insufficient_support')
        else:
            directory.mkdir()
            entries = [dict(id=digest(str(i)), rank=i+1, heading=0, center=[0]*3, corners=[[0]*3]*8,
                            coverage=1., margin_m=.01, production_reason=None, private_field=True)
                       for i in range(29)]
            raw = json.dumps(dict(session_id=wire.session_id, version=wire.version, catalog_id='a'*64,
                                  items=entries, recommended_id=None, status='SEARCH_INCOMPLETE'))
            (directory/'catalog.json').write_text(raw)
            data.update(catalog_id='a'*64, recommended_id=None, catalog_sha256=digest(raw),
                        diagnostic='SEARCH_INCOMPLETE')
        summary = directory/'summary.json'
        summary.write_text(json.dumps(data))

        def wait():
            assert self.release.wait(10)
            return StudyResult(visualization_ref=str(summary.relative_to(self.folder)),
                               diagnostic=data['diagnostic'])
        return wait


@pytest.fixture
def rig(tmp_path, request, monkeypatch):
    folder = Path(os.environ.get('OUT', tmp_path))/request.node.name
    folder.mkdir()
    sensor = Sensor(folder, monkeypatch)
    sensor.session.begin()
    backend = Dashboard(sensor, folder)
    with serve(str(folder), backend):
        web = LocalWeb(str(folder))
        x = sensor._current.measured['3'].index(1)
        req = confirm(web.select(click(web.read(), x%149, x//149)))
        assert web.confirm(req).diagnostic == 'COMPLETED'
        assert web.confirm(req).diagnostic == 'REPLAY'
        view = web.read()
        ref, ids = commands(web, view)
        try:
            yield Row(sensor=sensor, web=web, view=view, ref=ref, ids=ids, folder=folder, backend=backend)
        finally:
            sensor.release.set()
            sensor.session.invalidate()


def test_latest_only(rig):
    f = rig.sensor
    original = (rig.folder/'prepare.cdr').read_bytes()
    f.release.clear()
    final = exercise(rig.web, rig.view, rig.folder, f.release, f.started)
    assert final['state'] == 'VERIFIED' and len(final['path']) == 6
    assert 'joints' not in json.dumps(final)
    assert final['production_reason'] == 'insufficient_support'
    assert f.calls == f.samples == ['test-request', 'A', 'C']
    assert (rig.folder/'prepare.cdr').read_bytes() == original
    wires = [deserialize_message(p.read_bytes(), PrepareStudyCandidate.Request)
             for p in rig.folder.glob('requests/*/prepare.cdr')]
    assert sorted(w.request_id for w in wires) == ['A', 'C']
    assert len({w.domain.domain_sha256 for w in wires}) == 2


def test_concurrent_replay(rig):
    barrier = Barrier(20)

    def choose(index):
        barrier.wait(5)
        return rig.backend.candidate('choose', **rig.ref, request_id='same', placement_id=rig.ids[0])

    with ThreadPoolExecutor(20) as executor:
        assert {reply['sequence'] for reply in executor.map(choose, range(20))} == {1}
    assert completed(rig.web, rig.ref, 'same')['state'] == 'VERIFIED'
    with pytest.raises(ValueError, match='REQUEST_CONFLICT'):
        rig.web.candidate('choose', **rig.ref, request_id='same', placement_id=rig.ids[1])
    assert rig.sensor.calls == rig.sensor.samples == ['test-request', 'same']


def test_page(rig):
    last = rig.web.candidate('catalog', **rig.ref, offset=25)
    assert last['total'] == 29 and len(last['items']) == 4 and not last['recommended']
    assert 'private_field' not in json.dumps(last)
    assert not rig.web.candidate('catalog', **rig.ref, offset=50)['items']
    assert rig.sensor.calls == ['test-request']


def test_timing_probe(rig):
    measure(rig.web, rig.view, rig.folder)
    assert len(rig.sensor.calls) == 61
    assert rig.sensor.stream.track.sequence == 60


def move(sensor):
    sample = JointState(name=list(OPERATION_JOINTS), position=[.05]+[0.]*5)
    sample.header.stamp.sec = 6
    sensor.ports.joints.append(sample)
    sensor.spin_once()


@pytest.mark.parametrize('case,reason', [
    ('version', 'STALE_VIEW'), ('placement', 'UNKNOWN_PLACEMENT'), ('catalog', 'STALE_CATALOG'),
    ('forged', 'INVALID_FIELDS'), ('box', 'STALE_VIEW'), ('model', 'STALE_VIEW'),
    ('observation', 'STALE_VIEW'), ('expired', 'STALE_VIEW'), ('motion', 'OBSERVATION_POSE_CHANGED'),
    ('reselect', 'STALE_VIEW'), ('reconnect', 'STALE_VIEW'), ('silent', 'STALE_VIEW')])
def test_rejected(rig, case, reason):
    f = rig.sensor
    body = dict(rig.ref, placement_id=rig.ids[0], request_id='one')
    if case == 'version':
        body['version'] += 1
    elif case == 'catalog':
        body['catalog_id'] = 'f'*64
    elif case == 'placement':
        body['placement_id'] = 'f'*64
    elif case == 'forged':
        body['pose'] = [0., 1.]
    elif case == 'box':
        f._current.evidence.generation += 1
    elif case == 'model':
        from rcl_interfaces.msg import Parameter, ParameterEvent
        f._configuration_event(ParameterEvent(node='/joint_operation_prepare',
                                             changed_parameters=[Parameter(name='robot_description')]))
    elif case == 'observation':
        f.stream.track.failure = 'TRACK_RESET'
    elif case == 'silent':
        f.stream.track.first = (0, 0, 5, 5)
        f.stream.track.last_stamp_ns = f.stamp-10**9-1
        f.spin_once()
    elif case == 'expired':
        f.elapsed = 300*10**9
    elif case == 'motion':
        move(f)
        assert rig.web.candidate('catalog', **rig.ref, offset=0)['historical']
    elif case == 'reselect':
        rig.web.cancel(rig.view.session_id, rig.view.version)
        assert rig.web.read().state == 'SELECTABLE'
    elif case == 'reconnect':
        f.session.begin()
    with pytest.raises(ValueError, match=reason):
        rig.web.candidate('choose', **body)
    assert f.calls == f.samples == ['test-request']


@pytest.mark.parametrize('case', ['map', 'scene'])
def test_revoke_during_recapture(rig, case):
    f = rig.sensor
    if case == 'map':
        f.latest = Row(source=replace(f.captured.source, map_revision=2))
    else:
        f.scene.name = 'changed'
    rig.web.candidate('choose', **rig.ref, placement_id=rig.ids[1], request_id='one')
    with pytest.raises(ValueError, match='STALE_VIEW'):
        completed(rig.web, rig.ref, 'one')
    assert f.diagnostic == 'MAP_OR_SCENE_CHANGED'
    assert f.samples == ['test-request', 'one'] and f.calls == ['test-request']


def test_motion_cancels_pending_and_disables_path(rig):
    f = rig.sensor
    f.release.clear()
    rig.web.candidate('choose', **rig.ref, placement_id=rig.ids[1], request_id='one')
    assert f.started.wait(2)
    rig.web.candidate('choose', **rig.ref, placement_id=rig.ids[0], request_id='two')
    move(f)
    f.release.set()
    for key in ('one', 'two'):
        result = completed(rig.web, rig.ref, key)
        assert result['state'] == 'HISTORICAL' and not result['path']
    assert f.calls == ['test-request', 'one']
    f.stream.track.failure = 'TRACK_RESET'
    with pytest.raises(ValueError, match='STALE_VIEW'):
        rig.web.candidate('catalog', **rig.ref, offset=0)


@pytest.mark.parametrize('problem', ['id', 'segment', 'point', 'single', 'nan', 'blocked'])
def test_failed_results_never_draw(rig, problem):
    if problem == 'blocked':
        rig.sensor.failure = 'NO_VALID_SOLUTION'
    rig.web.candidate('choose', **rig.ref, placement_id=rig.ids[1], request_id='one')
    first = completed(rig.web, rig.ref, 'one')
    if problem == 'blocked':
        assert first['state'] == 'FAILED' and first['diagnostic'] == 'NO_VALID_SOLUTION'
        assert first['path'] == []
        return
    assert first['state'] == 'VERIFIED'
    path, = rig.folder.glob('*/requests/*/summary.json')
    report = json.loads(path.read_bytes())
    if problem == 'id':
        report['placement_id'] = rig.ids[0]
    elif problem == 'segment':
        report['path'].reverse()
    elif problem == 'point':
        report['path'][0]['points'] = []
    elif problem == 'single':
        report['path'][0]['points'].pop()
    elif problem == 'nan':
        report['path'][0]['points'][0][0] = float('nan')
    path.write_text(json.dumps(report))
    failed = completed(rig.web, rig.ref, 'one')
    assert failed['state'] == 'FAILED' and not failed['path']


def test_page_boundary(rig):
    from aiohttp import web
    from study_candidates import candidate_action

    body = dict(rig.ref, placement_id=rig.ids[1], request_id='../fake')
    with pytest.raises(web.HTTPBadRequest):
        candidate_action(rig.web, 'choose', body)
    with pytest.raises(web.HTTPConflict):
        candidate_action(rig.web, 'choose', dict(body, request_id='valid', placement_id='forged'))
    assert rig.sensor.calls == ['test-request']


def test_reverse_clock_before_dispatch(rig):
    f = rig.sensor
    f._last_clock = f.stamp+1
    rig.web.candidate('choose', **rig.ref, placement_id=rig.ids[1], request_id='one')
    with pytest.raises(ValueError, match='STALE_VIEW'):
        completed(rig.web, rig.ref, 'one')
    assert f.diagnostic == 'CLOCK_ROLLBACK'
    assert f.calls == f.samples == ['test-request']


def test_page_rejects_wrong_origin_or_key(rig, monkeypatch):
    import asyncio
    from aiohttp.test_utils import TestClient, TestServer
    from orin_web_lite import study_web
    from study_candidates import SCHEMA
    for op, schema in SCHEMA.items():
        monkeypatch.setitem(study_web.SCHEMA, op, schema)

    async def run():
        async with TestClient(TestServer(study_web.create_app(rig.web))) as client:
            same = str(client.make_url('/')).rstrip('/')
            command = dict(rig.ref, placement_id=rig.ids[0], request_id='one')
            for origin, key in [('http://example.com', 'key'), (same, 'stale'), (same, '')]:
                response = await client.post('/study/choose', json=command,
                                             headers={'Origin': origin, 'X-Study-Key': key})
                assert response.status == 403
                await response.read()

    asyncio.run(run())
    assert rig.sensor.calls == ['test-request']


def test_confirmation_clock_can_advance_while_worker_waits(rig):
    f = rig.sensor
    original = f.session._capture

    def delayed(request, confirmed, entered):
        f.stamp += 1
        f.spin_once()
        return original(request, confirmed, entered)

    f.session._capture = delayed
    rig.web.candidate('choose', **rig.ref, placement_id=rig.ids[0], request_id='one')
    assert completed(rig.web, rig.ref, 'one')['state'] == 'VERIFIED'
