"""Exercise display filtering using row metadata only, without a map or robot."""
import pytest

from study_catalog_page import catalog_page, index_catalog


def catalog():
    rows = []
    for i in range(27):
        for pose, heading in [('WDH', 0), ('WHD', 0), ('DWH', 90)]:
            rank = len(rows) + 1
            rows.append(dict(id=str(rank), rank=rank, pose_id=pose, heading=heading + 180*(i % 2),
                             center=None, corners=None, coverage=None, margin_m=None,
                             production_reason=None, private='hidden'))
    return dict(session_id='review', version=2, catalog_id='catalog', recommended_id='3',
                items=rows, status='STUDY_VERIFIED', rejections={'HWD': {'coverage': 8}})


def test_filter_before_paging_and_keep_global_rank():
    indexed = index_catalog(catalog())
    page = catalog_page(indexed)
    assert page['counts'] == dict(ALL=81, WDH=27, WHD=27, DWH=27, HWD=0)
    assert len(page['items']) == 25 and page['recommended']['id'] == '3'
    side = catalog_page(indexed, 25, 'WHD')
    assert side['total'] == 27
    assert [(i['rank'], i['heading']) for i in side['items']] == [(77, 180), (80, 0)]
    assert all('private' not in item for item in side['items'])
    assert side['recommended_id'] == '3'
    empty = catalog_page(indexed, pose_id='HWD', planning_unavailable='missing measured joints')
    assert empty['total'] == 0 and empty['items'] == []
    assert empty['rejections']['HWD']['coverage'] == 8
    assert empty['planning_unavailable'] == 'missing measured joints'


def test_invalid_heading_duplicate_and_side_recommendation():
    with pytest.raises(ValueError, match='INVALID_RECOMMENDATION'):
        index_catalog(dict(catalog(), recommended_id='2'))
    for change in [dict(id='1'), dict(heading=90), dict(pose_id='other'), dict(pose_id=None)]:
        data = catalog()
        data['items'][1].update(change)
        with pytest.raises(ValueError, match='INVALID_CATALOG'):
            index_catalog(data)


def test_legacy_upright_and_invalid_queries():
    data = catalog()
    data.pop('rejections')
    data['items'] = [row for row in data['items'] if row.pop('pose_id') != 'WHD']
    indexed = index_catalog(data)
    assert catalog_page(indexed)['counts'] == dict(ALL=54, WDH=27, WHD=0, DWH=27, HWD=0)
    for args in [dict(offset=True), dict(offset=-1), dict(pose_id='other'), dict(pose_id=[])]:
        with pytest.raises(ValueError):
            catalog_page(indexed, **args)
