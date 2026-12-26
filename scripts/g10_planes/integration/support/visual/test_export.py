"""Negative control for stale map data and a positive clipped cell check."""
import numpy as np
import pytest
from g10_planes.integration.support.visual.export import inspect, load_grid


def test_unbound_map_fails():
    with pytest.raises(ValueError, match='DIGEST_MISMATCH'):
        load_grid(b'wrong snapshot')


def test_partial_cell_contact_and_unknown_are_not_rounded_to_whole_columns():
    heights = np.zeros((197,149),dtype='u1')
    heights[0,:3] = (1,255,0)
    support = dict(supported_area_m2=.00005, footprint_area_m2=.0002,
                   support_ratio=.25, unknown_columns=1, min_support_ratio=.6)
    best = dict(center_container=(-.73,-.98,.55),heading_rad=0,
                reason='unknown_above_floor',support=support)
    row = dict(targets=[],pose_id='WDH',yaw_deg=0,diagnostics=dict(best_rejected=best))
    result = inspect(row, heights, [20,10,20])
    assert result['base'] == [5.,0.,10.]
    assert [result[name] for name in ('contact','unknown','lower')] == [50,100,50]
    heights[0,1]=1
    with pytest.raises(ValueError,match='ARCHIVED_CONTACT_MISMATCH'):
        inspect(row, heights, [20,10,20])
