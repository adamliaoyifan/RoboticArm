"""Exercise frozen requests without starting ROS services."""
from dataclasses import replace
import os
from pathlib import Path
from time import monotonic


import pytest

from g10_planes.elevation.held_fixture import build_observer
from g10_planes.elevation.held_views import observe_support
from g10_planes.integration.support.held_scene import HeldCase, WORLD
from g10_planes.integration.support.held_trial import save
from g10_planes.integration.support.raised_case import PADS, measured_query
from g10_planes.integration.support.workload import AUTO, DIRECTIONS, sizes
from luggage_description.placement_rotation import placement_rotation
from luggage_planning.placement_prior.contracts import Snapshot


@pytest.fixture(scope='module')
def inputs(tmp_path_factory):
    root = tmp_path_factory.mktemp('measured')
    observer = os.getenv('HELD_VIEWS_EXECUTABLE') or build_observer(root/'observe_windows')
    scan, evidence, _ = observe_support(root/'pair', Path(observer), pads=PADS['carryon'])
    s = scan.source
    scene = Snapshot(s.scene_revision, s.map_revision, s.geometry_hash, 'model', WORLD,
                     scan.surface.surface_cdr, b'fixture')
    case = HeldCase('carryon', sizes()['carryon'], scene, WORLD)
    return dict(case=case, snapshot=scan, heights=evidence, task='fixed', owner='controlled-optical')


@pytest.fixture
def request_map(inputs):
    return measured_query(inputs['case'], inputs['snapshot'], inputs['heights'], PADS['carryon'], 'fixed')


def test_exact_cell_edge_and_requested_orientation(request_map, inputs):
    query = request_map
    target = next(query.targets(('DWH', 90)))
    assert target.translation[0] + .2 > .4
    outcome = query.manual(target, **inputs)
    assert outcome['eligible'] and not outcome['execution_permit']
    assert outcome['support']['support_ratio'] == pytest.approx(1-.08/.55)
    assert query.recheck(target, outcome, **inputs) == outcome
    for direction in DIRECTIONS:
        proposal = next(query.targets(direction))
        assert placement_rotation(proposal.quaternion_xyzw).pose_id == direction[0]
        assert query.assess(proposal, **inputs)['target']['translation'] == proposal.translation
    assert all(not placement_rotation(t.quaternion_xyzw).depth_up for t in query.targets(AUTO))
    with pytest.raises(ValueError, match='OUTSIDE_AUTOMATIC'):
        query.automatic(next(query.targets(('WHD', 0))), **inputs)
    with pytest.raises(ValueError, match='MISMATCH'):
        next(query.targets(('HWD', 0)))


@pytest.mark.parametrize('key', ['case', 'snapshot', 'owner', 'task', 'heights'])
def test_old_request_cannot_be_revived(inputs, request_map, key):
    invalid = dict(case=replace(inputs['case'], wdh=sizes()['standard']),
                   snapshot=replace(inputs['snapshot']), owner='other', task='next',
                   heights=replace(inputs['heights'], calibration_digest='missing'))
    target = next(request_map.targets(('DWH', 90)))
    for context in (dict(inputs, **{key: invalid[key]}), inputs):
        with pytest.raises(ValueError, match='STALE_MEASURED'):
            request_map.manual(target, **context)


def test_manual_does_not_reselect(inputs, request_map):
    target = next(request_map.targets(('DWH', 90)))
    before = request_map.manual(target, **inputs)
    moved = replace(target, translation=(.55, *target.translation[1:]))
    verdict = request_map.manual(moved, **inputs)
    assert not verdict['eligible'] and verdict['target']['translation'] == moved.translation
    with pytest.raises(ValueError, match='CHANGED_PLACEMENT'):
        request_map.recheck(moved, before, **inputs)


def test_repeated_queries(inputs, request_map):
    query = request_map
    target = next(query.targets(('DWH', 90)))
    reference = query.assess(target, **inputs)
    checks = [query.assess, query.automatic, query.manual,
              lambda t, **kw: query.recheck(t, reference, **kw)]
    rows = []
    for i in range(6):
        for key, fn in list(zip(('query','automatic','manual','recheck'), checks))[::(-1)**i]:
            start = monotonic()
            result = fn(target, **inputs)
            rows.append(dict(mode=key, seconds=monotonic()-start, index=i))
            assert result == reference
    if os.getenv('HELD_RUN') == 'raised':
        save(Path(os.environ['JOINT_ENDPOINT_EVIDENCE_DIR']).parent/'hot.json', rows)
    assert max(r['seconds'] for r in rows) <= .25
