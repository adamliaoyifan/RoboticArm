"""Independent numerical metrics and installed-O consequences for fixed views."""
import base64
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import yaml

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'consumer_scope01'
spec=importlib.util.spec_from_file_location('geometry',ROOT/'measure_projection_control.py')
g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
OWNER=ROOT/'owner_replay02'
EXE=OWNER/'build/replay'


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def write(path,value):path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def owner_replay(label,pose,rotation,frames):
    folder=OUT/('owner_'+label);folder.mkdir()
    paths=[]
    for i,xyz in enumerate(frames,1):
        path=folder/f'frame{i}.bin';np.asarray(xyz,dtype='<f8').tofile(path);paths.append(path)
    write(folder/'input.json',dict(rotation=rotation.flatten().tolist(),translation=pose[:3].tolist(),frames=list(map(str,paths))))
    inputs=paths+[EXE,OWNER/'geometry.yaml',OWNER/'observer.yaml',folder/'input.json',Path(__file__)]
    identity={str(p):digest(p) for p in inputs};write(folder/'identity.json',identity)
    command=[str(EXE),str(OWNER/'geometry.yaml'),str(OWNER/'observer.yaml'),str(folder/'input.json'),str(folder/'snapshots.jsonl')]
    write(folder/'command.json',command)
    started=time.monotonic()
    with (folder/'stdout.log').open('xb') as stdout,(folder/'stderr.log').open('xb') as stderr:
        result=subprocess.run(command,stdout=stdout,stderr=stderr,timeout=120)
    write(folder/'execution.json',dict(returncode=result.returncode,elapsed_s=time.monotonic()-started))
    if result.returncode:raise RuntimeError('OWNER_REPLAY_FAILED:'+label)
    assert all(digest(Path(p))==sha for p,sha in identity.items())
    rows=[]
    for line in (folder/'snapshots.jsonl').read_text().splitlines():
        data=json.loads(line)
        occupied=[cell[:3] for cell in data['cells'] if cell[3]==2]
        free=sum(cell[3]==1 for cell in data['cells'])
        rows.append(dict(frame=data['frame'],occupied=occupied,known_free=free,
            unknown=sum(c[2] for c in data['surface'])-len(data['cells']),
            observed_revision=data['observed_revision'],status=data['status'],
            passed=data['status']=='INTEGRATED' and data['observed_revision']==data['frame'] and not occupied and free>0))
    assert len(rows)==3
    return rows


def main():
    assert digest(EXE)==json.loads((OWNER/'build/executable.json').read_text())['sha256']
    config=yaml.safe_load((OWNER/'geometry.yaml').read_text())
    assert hashlib.sha256(config['descriptor_json'].encode()).hexdigest()==config['descriptor_sha256']
    hull=json.loads(config['descriptor_json'])
    # Qualify the actual footprint convention before reading any new cloud.
    def footprint(xy):
        return (np.abs(xy[...,0])<=hull['length']/2)&(xy[...,1]>=-hull['width']/2)&(xy[...,1]<=hull['chamfer']['floor_y'])
    assert footprint(np.array([[0.,0.],[0.,.55],[.8,0.],[0.,.6]])).tolist()==[True,True,False,False]
    numerical=[];owners=[]
    cases=json.loads((OUT/'cases.json').read_text())
    for case in cases:
        name=case['name'];folder=OUT/('candidate_'+name)
        pose,rotation,floor,truth,known,_,h,v=g.scene(folder)
        direction=np.stack([np.cos(v)*np.cos(h),np.cos(v)*np.sin(h),np.sin(v)],axis=-1)
        with np.errstate(invalid='ignore'):
            exact=direction*truth[...,None];world_truth=exact@rotation.T+pose[:3]
        exact[~known]=np.nan
        domain=known&footprint(world_truth[...,:2])
        baseline=g.frames(OUT/('nearest_'+name));candidate=g.frames(folder)
        assert len(baseline)==len(candidate)==3
        for i,((xyz,finite),(old,old_finite)) in enumerate(zip(candidate,baseline)):
            cloud=json.loads((folder/('cloud.json' if i==0 else f'cloud{i+1:02}.json')).read_text())
            field=next(f for f in cloud['field'] if f['name']=='intensity')
            flag=np.ndarray(finite.shape,dtype='<f4',buffer=base64.b64decode(cloud['data']),offset=field['offset'],strides=(cloud['rowStep'],cloud['pointStep']))
            with np.errstate(invalid='ignore'):
                world=xyz.astype(float)@rotation.T+pose[:3]
                azimuth=(np.arctan2(xyz[...,1].astype(float),xyz[...,0].astype(float))-h+np.pi)%(2*np.pi)-np.pi
                elevation=np.arctan2(xyz[...,2].astype(float),np.hypot(xyz[...,0].astype(float),xyz[...,1].astype(float)))-v
                delta=np.abs(np.linalg.norm(xyz.astype(float),axis=-1)-truth)-np.abs(np.linalg.norm(old.astype(float),axis=-1)-truth)
            err=np.abs(world[...,2][domain&finite]-floor)
            fallback=finite&old_finite&(flag==-1)
            common=known&finite&old_finite
            angular=float(max(np.abs(azimuth[finite]).max(),np.abs(elevation[finite]).max())) if finite.any() else None
            row=dict(case=name,frame=i+1,shape=list(xyz.shape),finite=int(finite.sum()),
                masks_equal=bool(np.array_equal(finite,old_finite)),
                stable=bool(np.array_equal(finite,candidate[0][1]) and np.array_equal(xyz[finite],candidate[0][0][finite])),
                angular_error_rad=angular,footprint_samples=int(domain.sum()),footprint_missing=int((domain&~finite).sum()),
                footprint_normal_max_m=float(err.max()) if len(err) else None,
                fallback_samples=int(fallback.sum()),fallback_exact=bool(np.array_equal(xyz[fallback],old[fallback])) if fallback.any() else None,
                global_regressions=int((common&(delta>.00002)).sum()),
                global_error_increase_max_m=float(delta[common].max()) if common.any() else None)
            row['passed']=bool(row['masks_equal'] and row['stable'] and angular is not None and angular<=2e-7)
            if case['shape']=='normal':
                row['passed'] &= bool(domain.sum()>=100 and not row['footprint_missing'] and len(err) and err.max()<=.00002 and row['fallback_exact'] is not False)
            else:row['passed'] &= xyz.shape==(1,360,3)
            numerical.append(row)
        if case['shape']=='normal':
            for mode,frames in [('analytic',[exact]*3),('nearest',[f[0] for f in baseline]),('candidate',[f[0] for f in candidate])]:
                owners.append(dict(case=name,mode=mode,frames=owner_replay(mode+'_'+name,pose,rotation,frames)))
        write(OUT/'qualification_progress.json',dict(numerical=numerical,owners=owners))
    result=dict(numerical=numerical,owners=owners,
        numerical_pass=all(r['passed'] for r in numerical),
        owner_candidate_pass=all(r['passed'] for group in owners if group['mode']=='candidate' for r in group['frames']),
        owner_analytic_pass=all(r['passed'] for group in owners if group['mode']=='analytic' for r in group['frames']),
        global_diagnostic_failures_retained=True,scored_units=0,product='not_evaluated')
    result['passed']=result['numerical_pass'] and result['owner_candidate_pass'] and result['owner_analytic_pass']
    write(OUT/'verdict.json',result)
    print(json.dumps({k:v for k,v in result.items() if k not in ('numerical','owners')}))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
