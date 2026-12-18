import pytest
from research.newton_scene.resource_cases import expected, window_summary


def test_window_counts():
    assert sum(map(len,expected('assets').values()))==28
    assert sum(map(len,expected('engines').values()))==19


def test_reject_gap_truncation_empty_image_or_pid_reuse():
    rows=[dict(t=i*.1,gpu=3,procs={'3':[i*.2,2**20]},vram_mib=8,board_w=12)
          for i in range(61)]
    w=dict(start=0.,end=6.,case='camera',n=90,finite_nonzero=50)
    stats=window_summary(rows,w,3)
    assert stats['cpu_pct']==pytest.approx(200) and stats['rss_mib']==1
    for partial in (rows[:-5], rows[:12]+rows[16:], rows[9:]):
        with pytest.raises(ValueError):
            window_summary(partial,w,3)
    with pytest.raises(ValueError):
        window_summary(rows,dict(w,finite_nonzero=0),3)
    rows[25]['procs']['3'][0]=0
    with pytest.raises(ValueError):
        window_summary(rows,w,3)
