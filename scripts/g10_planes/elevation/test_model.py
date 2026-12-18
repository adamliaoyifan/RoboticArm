import numpy as np
import pytest
from model import Frames, reduce_sensor, fuse, compare_occ, SYSTEMATIC


def sensor(z, seconds=None):
    if seconds is None:
        seconds = np.arange(len(z))
    ns = (np.array(seconds)*1e9).astype('i8')
    return reduce_sensor(Frames(np.zeros(len(z),int), ns, np.asarray(z, float)))


def test_missing_or_one_time_block_remains_unknown():
    x = fuse(sensor([755]*3,[0,.1,.2]), sensor([]), sensor([755]*4))
    assert not x['valid'].any() and np.isnan(x['mu_mm']).all()
    assert not x['conflict'].any()


def test_duplicate_rejected():
    with pytest.raises(ValueError, match='duplicate'):
        sensor([750,751],[1,1])


def test_correlation_floor_and_fusion():
    one=sensor([750]*4)
    x=fuse(one,sensor([754]*40),sensor([]))
    assert x['mu_mm'][0,0]==pytest.approx(752, abs=1e-10)
    assert x['variance_mm2'][0,0]==SYSTEMATIC**2+25/8
    assert x['sensor_bits'][0,0]==3
    assert sensor([750]*500)['variance'][0,0]==one['variance'][0,0]


@pytest.mark.parametrize('a,b,c', [([750]*3,[770]*3,[]),([750]*3,[],[781]*3),
    ([750]*10+[780]*3,[],[]),([750]*5+[910]*3,[],[])])
def test_disagreement_never_becomes_average(a,b,c):
    x=fuse(sensor(a),sensor(b),sensor(c))
    assert x['conflict'][0,0] and not x['valid'].any() and np.isnan(x['mu_mm']).all()


def test_occ_independent():
    x=fuse(sensor([760]*4),sensor([]),sensor([]))
    g=np.zeros((159,197,149),'u1')
    g[75,0,0]=1
    g[77,0,0]=2
    g.flags.writeable=False
    obs=compare_occ(x,g)
    assert obs['occ_free'][0,0] and obs['occ_above'][0,0] and x['valid'][0,0]
    assert obs['occ_at'][0,1]==255


def test_low_weight_depth_fallback_and_veto():
    x=fuse(sensor([]),sensor([]),sensor([755]*4),include_near=True)
    assert x['valid'][0,0] and x['sigma_mm'][0,0]>10
    y=fuse(sensor([755]*4),sensor([]),sensor([761]*4),include_near=True)
    assert 755<y['mu_mm'][0,0]<756
    z=fuse(sensor([755]*4),sensor([]),sensor([780]*4),include_near=True)
    assert not z['valid'].any() and z['conflict'][0,0]
    assert not z['sensor_bits'].any() and not z['use_near'].any()
