"""Continuous target validity survives search-lattice parity changes."""
import math
import pytest
from test_placement_query import observed_map
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_packing.placement_volume_query import KnownFreeVolume


@pytest.mark.parametrize('quaternion', [(0., 0., 0., 0.), (0., 0., 0., 2.),
                                       (0., 0., float('nan'), 1.)])
def test_invalid_quaternion_never_reaches_volume_verifier(quaternion):
    surface, _ = observed_map()
    calls = []
    gate = SelectedPoseAdmission(surface, (.12, .10, .1),
                                 volume_verifier=lambda candidate: calls.append(candidate))
    result = gate.pose_verdict((0., 0., .58), quaternion)
    assert not result['accepted']
    assert result['reason'] == 'invalid_placement_target'
    assert calls == []


def test_verifier_implementation_failure_is_not_missing_evidence():
    surface, _ = observed_map()

    def broken(candidate):
        raise RuntimeError('injected implementation failure')

    gate = SelectedPoseAdmission(surface, (.12, .10, .1), volume_verifier=broken)
    for diagnostics in (False, True):
        with pytest.raises(RuntimeError, match='injected implementation failure'):
            gate.pose_verdict((0., 0., .58), (0., 0., 0., 1.), diagnostics=diagnostics)
    missing = SelectedPoseAdmission(surface, (.12, .10, .1), volume_verifier=None)
    assert missing.pose_verdict((0., 0., .58), (0., 0., 0., 1.))['reason'] == 'volume_evidence_unavailable'


@pytest.mark.parametrize('yaw', [0., math.pi/2, math.pi, -math.pi/2])
@pytest.mark.parametrize('stack', [False, True])
def test_dimension_parity_change_keeps_actual_pose(yaw, stack):
    surface, evidence = observed_map()
    base = .1 if stack else 0.
    if stack:
        surface['height'] = [[base]*surface['ny'] for _ in range(surface['nx'])]
        # Full known-free XYZ above a measured support face.
    target = (.007, -.003, .53+base+.05)
    for size in ((.12,.099,.1),(.12,.101108,.1)):
        gate = SelectedPoseAdmission(surface, size, volume_verifier=KnownFreeVolume(evidence))
        assert gate(gate.candidate(target,yaw)) is None


@pytest.mark.parametrize('defect', ['wall','unknown','occupied','support'])
def test_small_change_is_not_a_blanket_deadband(defect):
    surface, evidence = observed_map()
    size, target = (.12,.10,.1), (0.,0.,.58)
    if defect == 'wall': target = (.18,0.,.58)
    if defect == 'unknown': evidence['states'] = [0]*len(evidence['states'])
    if defect == 'occupied': evidence['states'] = [2]*len(evidence['states'])
    if defect == 'support': target = (0.,0.,.68)
    gate = SelectedPoseAdmission(surface,size,volume_verifier=KnownFreeVolume(evidence))
    assert gate(gate.candidate(target,0.)) is not None


@pytest.mark.parametrize('defect',['wall','occupied','unknown'])
def test_two_mm_growth_crossing_real_boundary_refuses(defect):
    surface,evidence=observed_map()
    target=(.14,0.,.58) if defect=='wall' else (0.,0.,.58)
    if defect!='wall':
        # The old +X face is exactly at x=.06, a native cell boundary.
        ix=13;iy=10
        if defect=='occupied':surface['height'][ix][iy]=.1
        else:
            for iz in range(evidence['nz']):
                evidence['states'][(iz*surface['ny']+iy)*surface['nx']+ix]=0
    for size,expected in (((.12,.10,.1),True),((.124,.10,.1),False)):
        gate=SelectedPoseAdmission(surface,size,volume_verifier=KnownFreeVolume(evidence),params={'hull_margin':0.})
        assert (gate(gate.candidate(target,0.)) is None)==expected


@pytest.mark.parametrize('quaternion,span_x', [
    ((math.sqrt(.5), 0., 0., math.sqrt(.5)), .12),  # WHD
    ((.5, .5, .5, .5), .08),                       # HWD
])
@pytest.mark.parametrize('gap,reason', [(.049, 'same_layer_clearance'), (.050, None)])
def test_side_footprint_preserves_requested_layout_gap(quaternion, span_x, gap, reason):
    surface, evidence = observed_map()
    neighbor = dict(center_xy=(span_x/2 + gap + .02, 0.), size_lw=(.04, .10),
                    z_bottom=.53, z_top=.63)
    gate = SelectedPoseAdmission(surface, (.12, .10, .08), volume_verifier=KnownFreeVolume(evidence),
        placed_aabbs=[neighbor], params={'same_layer_clearance_m': .05})
    assert gate.pose_verdict((0., 0., .58), quaternion)['reason'] == reason
