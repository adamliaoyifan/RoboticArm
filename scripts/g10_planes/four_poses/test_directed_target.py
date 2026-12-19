"""Check directed selection against measured A/B windows and the original R1948 map."""
from dataclasses import replace
from hashlib import sha256
import itertools
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from luggage_planning.joint_operation.orientations import placement_orientation
from luggage_planning.joint_operation.preparation_search_policy import LegacyPreparationSearch
from luggage_planning.joint_operation.study_catalog import freeze_catalog, publish_catalog, read_catalog
from luggage_planning.joint_operation.study_search import DirectedStudy, compare
from luggage_planning.joint_operation.study_target import _bottom, check_catalog, open_request, resolve_target
from luggage_planning.placement_prior.plane_study import append_depth_up, select_plane, study_plane

from prescan_input import D, INPUT, dimensions, load, world


@pytest.fixture(scope='module')
def original():
    return load()


@pytest.mark.parametrize('label', 'AB')
def test_archived_manual_selection(tmp_path, original, label):
    snapshot, surface = original
    selection = select_plane(surface, 1)
    padding = yaml.safe_load((INPUT/'attachment.yaml').read_bytes())['planar_padding_m']
    size = dimensions(label)
    upright = study_plane(snapshot, selection, size, padding_m=padding)
    study = append_depth_up(snapshot, upright)
    assert upright.shortlist == study.shortlist and upright.truncated == study.truncated
    expected = json.loads((D/f'P1-{label}-rank.json').read_bytes())
    assert [p.window.key for p in upright.shortlist] == expected['shortlist']
    assert [p.window.key for p in study.ranked if not p.window.depth_up] == [
        p['id'] for p in expected['ranked']]
    # Stop before the first planning attempt. There is no retained grasp in these inputs.
    for_auto = {}
    assert compare(study, None, for_auto, lambda: True) is None
    assert [d['available'] for d in for_auto['directions']] == [
        sum(h in p.headings_deg for p in upright.ranked) for h in range(0, 360, 90)]

    frame = world()[2]
    binding = dict(session_id=selection.source.content_sha256, version=2,
                   detection_sha256=sha256((INPUT/label).read_bytes()).hexdigest())
    catalog_id = freeze_catalog(tmp_path, binding, study, frame)
    catalog = read_catalog(tmp_path, catalog_id)
    check_catalog(catalog, binding, catalog['created_ns'])
    with pytest.raises(ValueError, match='STUDY_CATALOG_EXPIRED'):
        check_catalog(catalog, binding, catalog['created_ns'] + 300 * 10**9)
    other = 'B' if label == 'A' else 'A'
    with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
        check_catalog(catalog, dict(binding, detection_sha256=sha256((INPUT/other).read_bytes()).hexdigest()),
                      catalog['created_ns'])
    report = dict(binding, catalog_id=catalog_id, diagnostic='NO_FRESH_RETAINED_SUCTION_OBSERVATION')
    publish_catalog(tmp_path, report)
    page = json.loads((tmp_path/'catalog.json').read_bytes())
    assert page['rejections'] == study.rejections
    assert page['recommended_id'] is None
    assert len(set(item['id'] for item in page['items'])) == len(study.ranked)*2

    seen = set()
    for row in catalog['rows']:
        display = row['display']
        identity = display['pose_id'], display['heading']
        if identity in seen:
            continue
        seen.add(identity)
        row.update(dimensions=catalog['dimensions'])
        target = resolve_target(row, study)
        directed = DirectedStudy(study, target, None, None, manual=True)
        pose = directed.pose
        bottom = _bottom(pose, size)
        assert bottom.translation[2] == pytest.approx(study.bottom_z_m, abs=1e-9)
        matrix = Rotation.from_euler('z', target.heading, degrees=True).as_matrix()
        if row['depth_up']:
            matrix = matrix @ np.array([[1,0,0], [0,0,-1], [0,1,0]])
            with pytest.raises(ValueError, match='STUDY_RANK_MISMATCH'):
                DirectedStudy(study, target, None, None)
            assert not LegacyPreparationSearch().allows(target.placement())
        policy = LegacyPreparationSearch().for_target(target.placement())
        assert policy.allows(target.placement())
        reverse = replace(target, heading=(target.heading + 180) % 360).placement()
        with pytest.raises(ValueError, match='STUDY_TARGET_MISMATCH'):
            policy.allows(reverse)
        assert placement_orientation(pose).value == identity[0].lower()
        np.testing.assert_allclose(Rotation.from_quat(pose.quaternion_xyzw).as_matrix(), matrix, atol=1e-9)
        local = np.array(list(itertools.product((-1, 1), repeat=3))) * size / 2
        corners = local @ matrix.T + pose.translation
        points = Rotation.from_quat(frame.quaternion_xyzw).apply(corners) + frame.translation
        distances = np.linalg.norm(points[:, None] - display['corners'], axis=-1)
        assert np.max(np.min(distances, axis=1)) <= 1e-6
        for wrong in (dict(row, depth_up=not row['depth_up']),
                      dict(row, display=dict(display, heading=(target.heading+180) % 360)),
                      dict(row, dimensions=dimensions(other))):
            with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
                resolve_target(wrong, study)
        with pytest.raises(ValueError, match='STUDY_CANDIDATE_STALE'):
            resolve_target(row, replace(study, selection=select_plane(surface, 3)))
    assert seen == {(name, angle + turn) for name, angle in (
        ('WDH', 0), ('DWH', 90), ('WHD', 0), ('HWD', 90)) for turn in (0, 180)}
    open_request(tmp_path, catalog_id)
    with pytest.raises(ValueError, match='STUDY_REQUEST_CLOSED'):
        open_request(tmp_path, catalog_id)


@pytest.mark.parametrize('stage,metric,reason', [
    ('CONTACT_PROPOSAL', 'proposal_reasons', 'CONTACT_CENTRE_SEARCH_INCOMPLETE'),
    ('DIRECTED_QUALITY', 'quality_batch_reasons', 'CONTACT_QUALITY_REFUSED:STALE'),
    ('DIRECTED_QUALITY', 'quality_contact_reasons', 'INSUFFICIENT_SEAL'),
])
def test_manual_refusal_preserves_contact_stage(stage, metric, reason):
    from luggage_planning.joint_operation.study_search import manual_failure
    detail = dict(furthest_stage=stage, proposals_accepted=0, quality_contacts_accepted=0,
                  quality_contact_reasons={}, quality_batch_reasons={}, proposal_reasons={})
    detail[metric][reason] = 1
    assert manual_failure([('preparation_search_evidence', detail)]) == stage+':'+reason
    assert manual_failure([]) == 'SEARCH_INCOMPLETE'
