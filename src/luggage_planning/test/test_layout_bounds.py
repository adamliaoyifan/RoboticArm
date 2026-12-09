import math
import pytest
from luggage_planning.joint_operation.layout_bounds import strictly_dominated_prefix


@pytest.mark.parametrize('prefix,incumbent,expected', [
    ((False,2),(False,1,True,1000.),True),
    ((True,0),(False,10000,True),True),
    ((False,1),(False,1,False),False),
    ((False,0),(False,1,False),False),
    ((False,2),None,False),
    ((),(False,1),False),
    ((False,2),(False,),False),
    ((False,math.nan),(False,1),False),
    ((False,2),(False,math.inf),False),
])
def test_only_strict_finite_prefix_dominance_prunes(prefix,incumbent,expected):
    assert strictly_dominated_prefix(prefix,incumbent) is expected
