"""Check deterministic replay and summarize two elevation variants."""
import argparse
import csv
from pathlib import Path
import numpy as np
from model import SHAPE, SYSTEMATIC


def verify(first, second):
    assert (first/'summary.json').read_bytes()==(second/'summary.json').read_bytes()
    maps={}
    for name in ('strict','joint'):
        a=dict(np.load(first/(name+'.npz')))
        b=dict(np.load(second/(name+'.npz')))
        assert a.keys()==b.keys()
        for k in a:
            np.testing.assert_array_equal(a[k],b[k],err_msg=k)
        maps[name]=a
        valid=a['valid']
        assert valid.shape==SHAPE and not np.any(valid & a['conflict'])
        for k in ('mu_mm','variance_mm2','sigma_mm','low_mm','high_mm'):
            assert np.array_equal(valid,np.isfinite(a[k])) and np.isnan(a[k][~valid]).all()
        assert (a['sigma_mm'][valid]>=SYSTEMATIC).all()
        assert ((a['low_mm']<a['mu_mm']) & (a['mu_mm']<a['high_mm']))[valid].all()
        assert valid.sum() >= 30
        print(name,'cells',valid.sum(),'state counts',np.bincount(a['occ_at'][valid],minlength=4))
        csvname=name+'.csv'
        assert (first/csvname).read_bytes()==(second/csvname).read_bytes()
        with (first/csvname).open() as f:
            rows=list(csv.DictReader(f))
        assert len({(r['box'],r['key']) for r in rows})==len(rows)==212
        def values(k):
            return np.array([float(r[k]) for r in rows])
        coverage=values('valid_fraction')
        assert np.all(coverage+values('conflict_fraction')<=1+1e-10)
        for h in (755,760,770):
            mass=values(f'mass_{h}')
            same=values(f'conservative_mass_{h}')
            assert np.all((0<=same)&(same<=mass)&(mass<=coverage)&(coverage<=1))
            print(name,h,'max valid, mass, same layer mass',coverage.max(),mass.max(),same.max())
    new=maps['joint']['valid'] & ~maps['strict']['valid']
    print('additional',new.sum(),'state counts',np.bincount(maps['joint']['occ_at'][new],minlength=4))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('first',type=Path)
    parser.add_argument('second',type=Path)
    args=parser.parse_args()
    verify(args.first,args.second)
