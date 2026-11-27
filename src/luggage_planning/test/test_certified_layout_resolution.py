"""Certified layout preferences: grid-scale ties never waive safety or depth."""
import itertools

from luggage_planning.joint_operation.certified_layout import CertifiedLayoutSelection


def score(name, *, rectangle=1840, opening=5435, gap=.1209, boundary=0,
          region=0, fragments=1, upper=False, height=0.):
    return (upper, height, region, boundary, -rectangle, -opening,
            fragments, gap, -.3, .05, .1, 100, name)


def select(rows, tolerance=90):
    owner = CertifiedLayoutSelection(area_tolerance_cells=tolerance)
    for row in rows:
        _, chosen = owner.retain(row, row[-1])
    return chosen, owner.last_decision


def test_small_area_gain_does_not_override_closer_certified_pose():
    near = score('near')
    far = score('far', opening=5461, gap=.1373)
    for rows in ((near, far), (far, near)):
        chosen, decision = select(rows)
        assert chosen == 'near'
        assert 'neighbor_gap' in decision['excluded'].values()


def test_material_rectangle_gain_boundary_risk_and_door_remain_distinct():
    near = score('near')
    assert select((near, score('usable', rectangle=2000, gap=.3)))[0] == 'usable'
    assert select((near, score('boundary', rectangle=3000, gap=.01, boundary=1)))[0] == 'near'
    assert select((score('closed', rectangle=100, opening=0, gap=0.),
                   score('open', rectangle=10, opening=10, gap=.5)))[0] == 'open'


def test_reconsider_old_candidates_without_order_dependence_or_depth_chaining():
    rows = (score('near', rectangle=1000, opening=1000, gap=.05),
            score('middle', rectangle=1080, opening=1020, gap=.2, region=1),
            score('new', rectangle=1120, opening=1030, gap=.3),
            score('door', rectangle=5000, opening=5000, gap=.01, region=2))
    assert {select(order)[0] for order in itertools.permutations(rows)} == {'middle'}


def test_floor_and_support_height_precede_area_and_closeness():
    floor = score('floor', gap=.4)
    assert select((floor, score('stack', rectangle=5000, gap=0., upper=True, height=.3)))[0] == 'floor'


def test_repeated_candidate_certificates_keep_separate_trace_identities():
    owner = CertifiedLayoutSelection(area_tolerance_cells=90)
    row = score('same')
    owner.retain(row, object())
    owner.retain(row, object())
    assert len(owner.last_decision['certificates']) == 2
    assert owner.last_decision['winner_certificate_index'] == 0
    assert owner.last_decision['excluded'][1] == 'stable_equal_score'
