"""Independent corner, tool, footprint and expiry checks for all 16 directions."""
from dataclasses import replace
from itertools import product
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.placement_rotation import placement_rotation
from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.joint_operation.study_catalog import freeze_catalog, read_catalog, read_target
from luggage_planning.joint_operation.study_target import check_catalog, resolve_target
from luggage_planning.place.waypoint_generator import DEFAULT_PLACE_CLEARANCE_Z, PLACE_RELEASE_GAP_M
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.plane_study import Proposal
from luggage_planning.placement_prior.plane_windows import Window
from prescan_input import dimensions


ORIGIN = Transform((0., 0., 0.), (0., 0., 0., 1.))


def study(size, side, turn):
    w, d, h = size
    height = d if side else h
    a, b = (w, h) if side else (w, d)
    if turn % 2:
        a, b = b, a
    window = Window(1, 2, int(np.ceil(a * 100)), int(np.ceil(b * 100)), 90 * (turn % 2),
                    (.35, .48, .2 + height / 2), side)
    proposal = Proposal(window, 1., 1., .03, 1., .02, 'insufficient_support')
    return SimpleNamespace(dimensions=size, ranked=[proposal], padding_m=.01)


@pytest.mark.parametrize('label,side,turn', list(product('AB', [False, True], range(4))))
def test_directed_geometry(tmp_path, label, side, turn):
    size = dimensions(label)
    original = study(size, side, turn)
    digest = freeze_catalog(tmp_path, {}, original, ORIGIN)
    data = read_catalog(tmp_path, digest)
    row = dict(data['rows'][turn // 2], dimensions=data['dimensions'])
    target = resolve_target(row, original)
    pose = target.placement().container_from_box
    matrix = Rotation.from_euler('z', turn * 90, degrees=True).as_matrix()
    if side:
        matrix = matrix @ np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])
    xyz = np.array(pose.translation)
    corners = np.array(list(product((-1., 1.), repeat=3))) * size / 2 @ matrix.T + xyz
    display = row['display']
    distances = np.linalg.norm(corners[:, None] - display['corners'], axis=2)
    assert distances.min(axis=1).max() <= 1e-6
    assert corners[:, 2].min() == pytest.approx(.2, abs=1e-6)
    extents = np.ptp(corners, axis=0)
    for sign in (1, -1):
        decoded = placement_rotation(sign * np.array(pose.quaternion_xyzw))
        np.testing.assert_allclose(decoded.extents(size), extents, atol=1e-6, rtol=0)
        np.testing.assert_allclose(Rotation.from_quat(decoded.quaternion()).as_matrix(), matrix,
                                   atol=1e-6, rtol=0)
    offset = (.013, -.021, size[2] / 2)
    tool = Transform(offset, (1., 0., 0., 0.))
    settled, released, contact, approach, retreat = placement_waypoints(
        ORIGIN, pose, tool, measured_height=extents[2], depth_up=side)
    assert settled == pose
    gap = np.array([0., 0., PLACE_RELEASE_GAP_M])
    np.testing.assert_allclose(released.translation, xyz + gap, atol=1e-6, rtol=0)
    np.testing.assert_allclose(contact.translation, xyz + gap + matrix @ offset, atol=1e-6, rtol=0)
    np.testing.assert_allclose(released.inverse().compose(contact).translation, offset, atol=1e-6, rtol=0)
    np.testing.assert_allclose(approach.translation[:2], contact.translation[:2], atol=1e-6, rtol=0)
    if side:
        np.testing.assert_allclose(np.subtract(retreat.translation, contact.translation),
                                   matrix[:, 2] * DEFAULT_PLACE_CLEARANCE_Z, atol=1e-6, rtol=0)
    for delta in (.009, .010):
        changed = list(size)
        changed[1 if side else 2] += delta
        new = study(tuple(changed), side, turn)
        if delta < .010:
            after = resolve_target(row, new)
            assert after.heading == target.heading and after.proposal.window.key == target.proposal.window.key
        else:
            with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
                resolve_target(row, new)
    window = original.ranked[0].window
    shifted = replace(window, center=(xyz[0] + .010, *xyz[1:]))
    original.ranked[0] = replace(original.ranked[0], window=shifted)
    with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
        resolve_target(row, original)


def test_expiry_and_tamper_after_warm_read(tmp_path):
    digest = freeze_catalog(tmp_path, {}, study(dimensions('A'), False, 0), ORIGIN)
    data = read_catalog(tmp_path, digest)
    key = data['rows'][0]['display']['id']
    metadata, row = read_target(tmp_path, digest, key)
    row['display']['id'] = 'changed'
    assert read_target(tmp_path, digest, key)[1]['display']['id'] == key
    for age_ns in (0, 300_000_000_000 - 1):
        check_catalog(metadata, {}, metadata['created_ns'] + age_ns)
    for age_ns in (-1, 300_000_000_000):
        with pytest.raises(ValueError, match='STUDY_CATALOG_EXPIRED'):
            check_catalog(metadata, {}, metadata['created_ns'] + age_ns)
    with (tmp_path / 'targets.json').open('ab') as stream:
        stream.write(b' ')
    with pytest.raises(ValueError, match='STUDY_CATALOG_CORRUPT'):
        read_target(tmp_path, digest, key)


@pytest.mark.parametrize('before,after', [(.280, .290), (.290, .280)])
def test_exact_cell_boundary(tmp_path, before, after):
    original = study((.32, .20, before), False, 0)
    digest = freeze_catalog(tmp_path, {}, original, ORIGIN)
    data = read_catalog(tmp_path, digest)
    row = dict(data['rows'][0], dimensions=data['dimensions'])
    with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
        resolve_target(row, study((.32, .20, after), False, 0))


def test_session_consumes_each_manual_observation_once(tmp_path):
    from luggage_planning.joint_operation.study_target import claim_capture

    def claim(i, domain, stamp, confirmation):
        claim_capture(tmp_path, SimpleNamespace(
            observation_id=i, domain_sha256=domain, stamp_ns=stamp), confirmation)

    claim('a', 'one', 10, 9)
    claim('b', 'two', 13, 11)
    for i, domain, confirmation in [('a', 'three', 14), ('c', 'one', 14), ('c', 'three', 13)]:
        with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
            claim(i, domain, 15, confirmation)
    claim('c', 'three', 15, 14)


def test_replacing_summary_invalidates_warm_lookup(tmp_path):
    import json
    from luggage_msgs.srv import PrepareStudyCandidate
    from luggage_planning.joint_operation.study_catalog import identity, publish_catalog
    from luggage_planning.joint_operation.study_target import lookup

    wire = PrepareStudyCandidate.Request(session_id='test', version=2)
    wire.catalog_id = freeze_catalog(tmp_path, identity(wire), study(dimensions('A'), False, 0), ORIGIN)
    wire.placement_id = read_catalog(tmp_path, wire.catalog_id)['rows'][0]['display']['id']
    report = dict(session_id='test', version=2, catalog_id=wire.catalog_id, diagnostic='SEARCH_PENDING')
    publish_catalog(tmp_path, report)
    path = tmp_path/'summary.json'
    path.write_text(json.dumps(report))
    assert lookup(tmp_path, wire)['display']['id'] == wire.placement_id
    path.write_text(json.dumps(dict(report, catalog_sha256='0'*64)))
    with pytest.raises(ValueError, match='STUDY_CATALOG_CORRUPT'):
        lookup(tmp_path, wire)
    path.write_text(json.dumps(dict(report, catalog_id='0'*64)))
    with pytest.raises(ValueError, match='STUDY_CATALOG_EXPIRED'):
        lookup(tmp_path, wire)


def test_catalog_refusal_preserves_stage_and_unexpected_failure_keeps_trace(tmp_path):
    from hashlib import sha256
    import json
    from threading import Lock

    from luggage_msgs.srv import PrepareStudyCandidate
    from luggage_planning.joint_operation.study_node import StudyNode

    node = SimpleNamespace(_active=Lock(), budget=SimpleNamespace(max_budget_s=30.),
                           _evidence=tmp_path, _begin_request_evidence=lambda: None)
    wire = PrepareStudyCandidate.Request(session_id='session', catalog_id='invalid')
    folder = tmp_path/sha256(wire.session_id.encode()).hexdigest()
    folder.mkdir()

    def submit(name, summary):
        (folder/'summary.json').write_text(summary)
        wire.request_id = name
        response = StudyNode.prepare_study(node, wire, PrepareStudyCandidate.Response())
        path = tmp_path/response.result.visualization_ref
        return path.parent, json.loads(path.read_bytes())

    _, report = submit('wrong', '{"catalog_id":"original"}')
    assert report['refusal_stage'] == 'catalog_lookup'
    assert report['refusal_reason'] == report['diagnostic'] == 'STUDY_CATALOG_EXPIRED'
    assert report['request_id'] == 'wrong' and not report['path']
    output, report = submit('damaged', '{')
    assert 'JSONDecodeError' in (output/'refusal.log').read_text()
    assert 'refusal_stage' not in report and not report['path']
