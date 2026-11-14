import math

import pytest

from luggage_planning.atlas.branch_quality import joint_limit_margin, local_joint_travel


def test_margin_uses_supplied_model_limits_and_keeps_outside_negative():
    assert joint_limit_margin((0., .7), ((-1., 1.), (-.8, .8))) == pytest.approx(.1)
    assert joint_limit_margin((0., .9), ((-1., 1.), (-.8, .8))) == pytest.approx(-.1)
    assert joint_limit_margin((0., .7), ((-1., 1.), (-2., 2.))) == 1.


def test_travel_preserves_winding_instead_of_shortcut_through_a_stop():
    assert local_joint_travel((-math.pi+.1, 0.), (math.pi-.1, 0.)) == pytest.approx(2*math.pi-.2)


@pytest.mark.parametrize('joints,limits', [((0.,), ()), ((math.nan,), ((-1., 1.),)),
                                          ((0.,), ((1., -1.),))])
def test_malformed_model_cannot_produce_a_quality_hint(joints, limits):
    with pytest.raises(ValueError):
        joint_limit_margin(joints, limits)
