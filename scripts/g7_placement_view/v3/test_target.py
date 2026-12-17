"""Behavior of the internal directed service and the one-pose admission boundary."""
from dataclasses import replace
from hashlib import sha256
import json
from threading import Lock
from types import SimpleNamespace

import numpy as np
import pytest
from rclpy.serialization import deserialize_message, serialize_message

from luggage_msgs.srv import PrepareStudyCandidate
from luggage_planning.joint_operation.study_catalog import freeze_catalog, identity, publish_catalog
from luggage_planning.joint_operation.study_node import StudyNode
from luggage_planning.joint_operation.study_search import DirectedStudy
from luggage_planning.joint_operation.study_target import lookup, open_request, resolve_target
from luggage_planning.joint_operation.study_validation import project_path
from test_catalog import study_with, CONTAINER
from test_solver import bound


@pytest.fixture
def ready(tmp_path):
    wire = PrepareStudyCandidate.Request(session_id='session', version=2, request_id='../directed')
    wire.selected.face_id = '3'
    session = tmp_path/sha256(wire.session_id.encode()).hexdigest()
    session.mkdir()
    study = study_with(10)
    wire.catalog_id = freeze_catalog(session, identity(wire), study, CONTAINER)
    report = dict(session_id=wire.session_id, version=wire.version, catalog_id=wire.catalog_id,
                  diagnostic='SEARCH_INCOMPLETE')
    publish_catalog(session, report)
    (session/'summary.json').write_text(json.dumps(report))
    view = json.loads((session/'catalog.json').read_bytes())
    wire.placement_id = view['items'][16]['id']
    restored = deserialize_message(serialize_message(wire), PrepareStudyCandidate.Request)
    assert restored == wire
    return session, restored, study, view


def test_manual_only_ninth_window_and_reverse(ready):
    session, wire, study, view = ready
    for index, heading in ((16, 0), (17, 180)):
        wire.placement_id = view['items'][index]['id']
        row = lookup(session, wire)
        target = resolve_target(row, study)
        with pytest.raises(ValueError, match='RANK_MISMATCH'):
            DirectedStudy(study, target, None, None)
        directed = DirectedStudy(study, target, None, None, manual=True)
        assert directed.target.rank == 8 and directed.target.heading == heading
        assert directed.pose.translation == (8., 0., .5)
        changed = SimpleNamespace(ranked=tuple(reversed(study.ranked)), dimensions=study.dimensions)
        assert resolve_target(row, changed).rank == 1


@pytest.mark.parametrize('field', ['heading', 'width', 'center', 'dimensions', 'key'])
def test_no_nearest_substitute(ready, field):
    session, wire, study, _ = ready
    row = lookup(session, wire)
    if field == 'heading':
        row['display']['heading'] = 180
    elif field == 'width':
        row['width'] += 1
    elif field == 'center':
        row['pose']['translation'][0] += 2e-8
    elif field == 'dimensions':
        study.dimensions = (4., 3., 1.)
    else:
        study.ranked = study.ranked[:8]+study.ranked[9:]
    with pytest.raises(ValueError, match='CANDIDATE_STALE'):
        resolve_target(row, study)


@pytest.mark.parametrize('error,expected', [
    ('id', 'UNKNOWN_PLACEMENT'), ('catalog', 'STUDY_CATALOG_EXPIRED'),
    ('face', 'STUDY_CANDIDATE_STALE'), ('model', 'STUDY_CANDIDATE_STALE'),
    ('time', 'STUDY_CATALOG_EXPIRED'), ('damage', 'STUDY_CATALOG_CORRUPT')])
def test_rejections_have_no_path(ready, error, expected, monkeypatch):
    session, wire, _, _ = ready
    if error == 'id':
        wire.placement_id = 'other'
    elif error == 'catalog':
        wire.catalog_id = 'other'
    elif error == 'face':
        wire.selected.face_id = '1'
    elif error == 'model':
        wire.evidence.model_sha256 = 'other'
    elif error == 'time':
        monkeypatch.setattr('luggage_planning.joint_operation.study_target.monotonic_ns', lambda: 10**20)
    else:
        (session/'catalog.json').write_bytes(b'{}')
    node = SimpleNamespace(_active=Lock(), budget=SimpleNamespace(max_budget_s=30.),
                           _evidence=str(session.parent), _begin_request_evidence=lambda:None)
    reply = StudyNode.prepare_study(node, wire, PrepareStudyCandidate.Response()).result
    assert reply.diagnostic == expected and not reply.segments
    path = session.parent/reply.visualization_ref
    assert path == session/'requests'/sha256(wire.request_id.encode()).hexdigest()/'summary.json'
    assert json.loads(path.read_bytes())['path'] == []
    with pytest.raises(ValueError, match='REQUEST_CLOSED'):
        open_request(session, wire.request_id)


def test_symlink_refused(ready):
    session, wire, _, _ = ready
    (session/'requests').symlink_to(session.parent)
    with pytest.raises(ValueError, match='EVIDENCE_FAILURE'):
        open_request(session, wire.request_id)


@pytest.mark.parametrize('error,expected', [('missing', 'STAGE_ORDER'), ('swapped', 'STAGE_ORDER'),
    ('joint_names', 'JOINT_ORDER'), ('tcp', 'INVALID_CONTACT')])
def test_invalid_trace(bound, error, expected):
    plan, _, _, _, model = bound
    model.path = ()
    model.urdf.tcp = lambda q, path: np.full((4, 4), np.nan)
    legs = list(plan.legs)
    if error == 'missing':
        legs.pop()
    elif error == 'swapped':
        legs[1], legs[2] = legs[2], legs[1]
    elif error == 'joint_names':
        legs[0] = replace(legs[0], joint_names=tuple(reversed(legs[0].joint_names)))
    with pytest.raises(ValueError, match=expected):
        project_path(replace(plan, legs=legs), model)


@pytest.mark.parametrize('reason', ['COLLISION', 'UNREACHABLE', 'SEARCH_INCOMPLETE',
                                    'STUDY_CERTIFICATION:compressed:REFUSED'])
def test_solver_refusal_does_not_publish_a_path(ready, reason, monkeypatch):
    from luggage_planning.joint_operation import study_node
    from luggage_msgs.msg import StudyResult

    session, wire, study, _ = ready
    attempts = []

    def refuse(wire, request, folder, report, deadline, row):
        target = resolve_target(row, study)
        attempts.append((target.rank, target.heading))
        if reason.startswith('STUDY_CERTIFICATION'):
            raise ValueError(reason)
        return StudyResult(diagnostic=reason)

    monkeypatch.setattr(study_node, 'resolve_request', lambda wire, budget:wire)
    connection = SimpleNamespace(begin=lambda *args:None, finish=lambda:None)
    node = SimpleNamespace(_active=Lock(), budget=SimpleNamespace(max_budget_s=30.),
                           _evidence=str(session.parent), _begin_request_evidence=lambda:None,
                           _record=lambda *args:None, connection_sessions=connection, solve=refuse)
    reply = StudyNode.prepare_study(node, wire, PrepareStudyCandidate.Response()).result
    assert reply.diagnostic == reason and not reply.segments
    summary = session.parent/reply.visualization_ref
    assert attempts == [(8, 0)] and json.loads(summary.read_bytes())['path'] == []
    assert not (summary.parent/'path.json').exists()


def test_recapture_preserves_contact_not_sensor_roundoff(ready):
    from dataclasses import replace
    session, wire, study, _ = ready
    row = lookup(session, wire)
    original = resolve_target(row, study)
    proposal = original.proposal
    x,y,z = proposal.window.center
    study.dimensions = (3.999999, 1.999, 1.002)
    window = replace(proposal.window, center=(x, y, z+.001))
    study.ranked = (replace(proposal, window=window),)
    assert resolve_target(row, study).placement().container_from_box.translation == window.center
    study.ranked = (replace(proposal, window=replace(window, center=(x,y,z+.002))),)
    with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
        resolve_target(row, study)
