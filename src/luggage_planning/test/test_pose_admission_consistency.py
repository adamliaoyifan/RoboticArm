"""Live adapters and replay agree; internal/capture faults stay failures."""
import math
import pytest
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.requests import admit_placement_targets
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from test_admission_replay import capture, replay, confirmed_grid, confirmed_volume

@pytest.mark.parametrize('yaw',[0.,math.pi/2,math.pi,3*math.pi/2,.3])
def test_bound_standalone_and_replay_share_pose_refusal(tmp_path,yaw):
    gate,geometry,_,_,_,_,_=capture(tmp_path)
    pose=Transform((0.,0.,.35),(0.,0.,math.sin(yaw/2),math.cos(yaw/2)))
    bound=gate.check(geometry,pose)
    rows=[]
    result=admit_placement_targets(confirmed_grid(),geometry.measured_dimensions_wdh,(pose,),
        volume=confirmed_volume(),geometry=geometry,release_gap_m=.05,
        obstacle_margin_xyz=(.01,.02,.03),on_verdict=rows.append)
    assert result==(bound['accepted'],)
    assert rows[0]['reason']==bound['reason']
    assert rows[0]['schema']==bound['schema']=='selected_pose_admission_v2'
    assert replay(tmp_path,bound['replay_sha256'])['parity'] is True
    if yaw==.3:assert bound['reason']=='invalid_placement_target'


def test_tilt_refusal_replays(tmp_path):
    gate,geometry,_,_,_,_,_=capture(tmp_path)
    pose=Transform((0.,0.,.35),(.01,0.,0.,math.sqrt(.9999)))
    result=gate.check(geometry,pose)
    assert result['reason']=='nonhorizontal_placement_target'
    assert replay(tmp_path,result['replay_sha256'])['parity'] is True

@pytest.mark.parametrize('diagnostics',[False,True])
def test_predicate_errors_are_not_input_refusals(monkeypatch,diagnostics):
    def fail(*a,**k):raise ValueError('internal predicate fault')
    monkeypatch.setattr(SelectedPoseAdmission,'_check',fail)
    with pytest.raises(ValueError,match='internal predicate fault'):
        admit_placement_targets(confirmed_grid(),(.2,.1,.2),
            (Transform((0.,0.,.35),(0.,0.,0.,1.)),),volume=confirmed_volume(),
            on_verdict=(lambda _:None) if diagnostics else None)


def test_invalid_target_capture_error_propagates(tmp_path,monkeypatch):
    gate,geometry,_,_,_,_,_=capture(tmp_path)
    def fail(*a,**k):raise OSError('capture unavailable')
    monkeypatch.setattr(gate.replay_store,'record',fail)
    with pytest.raises(OSError,match='capture unavailable'):
        gate.check(geometry,Transform((0.,0.,.35),(0.,0.,math.sin(.15),math.cos(.15))))
