"""Exact geometric-edge comparison controls; no planning performance claim."""
from connection_reuse_witness import edges


def test_close_joint_vectors_and_different_windings_are_not_merged():
    assert not edges([(0.,),(.1,)]) & edges([(0.,),(.101,)])
    assert not edges([(0.,),(.1,)]) & edges([(6.28,),(6.38,)])


def test_exact_reverse_edge_can_be_referenced_after_current_validation():
    assert edges([(0.,),(.1,)])==edges([(.1,),(0.,)])
