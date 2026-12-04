"""Native validation keeps the temporal bound and original joint winding."""
from types import SimpleNamespace
import pytest
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.motion.moveit_state_validity import sample_grid, sample_states


@pytest.mark.parametrize('derivatives',[0,1,2])
@pytest.mark.parametrize('duration_ns,count',[(1,2),(10_000_000,2),(10_000_001,3),(25_000_000,4)])
def test_fixed_bound_covers_knots_and_full_winding(derivatives,duration_ns,count):
    assert MAX_CERT_SAMPLE_DT_NS == 10_000_000
    start,end=(0.,)*5+(-6.2,),(0.,)*5+(6.2,)
    trajectory=SimpleNamespace(time_from_start_ns=(0,duration_ns),positions=(start,end),
        velocities=((0.,)*6,)*2 if derivatives else (),
        accelerations=((0.,)*6,)*2 if derivatives==2 else ())
    times,states=sample_grid(trajectory),sample_states(trajectory)
    assert len(times)==len(states)==count
    assert times[0]==0 and times[-1]==duration_ns
    assert all(0 < b-a <= 10_000_000 for a,b in zip(times,times[1:]))
    assert states[0]==pytest.approx(start)
    assert states[-1]==pytest.approx(end)
