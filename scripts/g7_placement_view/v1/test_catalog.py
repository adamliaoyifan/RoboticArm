"""The first page is a slice of the complete, directed catalog."""
from hashlib import sha256
import json
from math import sqrt
from types import SimpleNamespace

import pytest

from luggage_planning.joint_operation.study_catalog import freeze_catalog, publish_catalog, read_catalog
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.plane_study import Proposal, rank
from luggage_planning.placement_prior.plane_windows import Window


def study_with(count):
    proposals = [Proposal(Window(i, 0, 4, 2, 0, (float(i), 0., .5)), .7, .6, .02,
                          .1, None, 'insufficient_support') for i in reversed(range(count))]
    ranked, shortlist = rank(proposals, 8)
    return SimpleNamespace(ranked=ranked, shortlist=shortlist, dimensions=(4., 2., 1.))


CONTAINER = Transform((2., 3., 4.), (0., 0., sqrt(.5), sqrt(.5)))


@pytest.mark.parametrize('count', [0, 1, 4, 5, 6, 10])
def test_catalog(tmp_path, count):
    study = study_with(count)
    binding = dict(session_id='example', version=2)
    catalog_id = freeze_catalog(tmp_path, binding, study, CONTAINER)
    report = dict(binding, catalog_id=catalog_id,
                  diagnostic='SEARCH_INCOMPLETE' if count else 'NO_GEOMETRIC_WINDOW')
    publish_catalog(tmp_path, report)
    data = (tmp_path/'catalog.json').read_bytes()
    assert report['catalog_sha256'] == sha256(data).hexdigest()
    view = json.loads(data)
    assert view['recommended_id'] is None
    rows = read_catalog(tmp_path, catalog_id)['rows']
    lookup = {r['display']['id']: r for r in rows}
    assert len(lookup) == len(view['items']) == 2*count
    for i, item in enumerate(view['items']):
        assert lookup[item['id']]['key'] == f'c{i//2:03}_000_f0_h0'
        assert (item['rank'], item['heading']) == (i+1, i%2 * 180)
        assert item['center'] == pytest.approx((2., 3.+i//2, 4.5))
        assert item['production_reason'] == 'insufficient_support'
        assert 'key' not in item and 'pose' not in item
    if count:
        for index, sign in ((0, 1), (1, -1)):
            points = view['items'][index]['corners']
            for actual, (x, y, z) in zip(points, [(u,v,h) for h in (4., 5.)
                    for u,v in ((1,-2),(1,2),(-1,2),(-1,-2))], strict=True):
                assert actual == pytest.approx((2+x*sign, 3+y*sign, z), abs=1e-6)


def test_verified_recommendation_uses_window_and_heading(tmp_path):
    study = study_with(6)
    catalog_id = freeze_catalog(tmp_path, {}, study, CONTAINER)
    report = dict(session_id='s', version=2, catalog_id=catalog_id, heading=180,
                  window_key=study.ranked[3].window.key, candidate_id='pickup',
                  diagnostic='STUDY_VERIFIED')
    publish_catalog(tmp_path, report)
    view = json.loads((tmp_path/'catalog.json').read_bytes())
    assert view['recommended_id'] == view['items'][7]['id'] != 'pickup'


def test_duplicate_and_corruption(tmp_path):
    study = study_with(1)
    catalog_id = freeze_catalog(tmp_path, {}, study, CONTAINER)
    (tmp_path/'targets.json').write_bytes(b'{}')
    with pytest.raises(ValueError, match='CORRUPT'):
        read_catalog(tmp_path, catalog_id)
    study.ranked *= 2
    with pytest.raises(ValueError, match='DUPLICATE_PLACEMENT'):
        freeze_catalog(tmp_path, {}, study, CONTAINER)
