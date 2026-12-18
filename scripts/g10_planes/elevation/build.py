"""Replay one fixed P3 archive. No ROS or production map access."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from model import (Frames, SHAPE, GRID, ORIGIN, FLOOR, BLOCK_NS, SYSTEMATIC, grouped_median,
                   reduce_sensor, fuse, compare_occ)

INPUTS = {
    'lidar-rgbd-20261217-1947/lidar_fk.npz': '2b2f41731e1176ac11705c7cd853e4caa8066c31930aebaaaf8b4a05717d86ef',
    'lidar-rgbd-20261217-1947/depth_fk.npz': '4673977950b7d47eef368701966c38360e37b71c18fbf588e197176672288fdd',
    'occ-range-20261217-2231/expanded/range.u8': 'caa1cea4d6ae6f0c697008d4ff59da63b3abf79c1dcc57fc72fa641cd39d831b',
}


def load_archive(root):
    paths = [root/name for name in INPUTS]
    for path,digest in zip(paths, INPUTS.values()):
        if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
            raise ValueError(f'input mismatch: {path}')
    with np.load(paths[0]) as data:
        xyz = data['xyz']
        x,y = np.floor((xyz[:,:2]-ORIGIN)/GRID).astype(int).T
        keep = ((data['range']>=.6) & (x>=0) & (x<SHAPE[1]) & (y>=0) & (y<SHAPE[0]))
        cells = np.prod(SHAPE)
        key = data['frame'][keep]*cells + y[keep]*SHAPE[1] + x[keep]
        keys, height = grouped_median(key, (xyz[keep,2]-FLOOR)*1000)
        lidar = Frames(keys%cells, data['meta'][keys//cells,0], height)
    with np.load(paths[1]) as data:
        idx,n,z,depth = data['rows'].T
        stamp = np.repeat(data['stamp'],np.diff(data['off']))
        rows = Frames(idx.astype(int),stamp,z)
        dense = n>=8
        far = rows.select(dense & (depth>=600) & (depth<=6000))
        near = rows.select(dense & (depth>=260) & (depth<600))
    occ = np.memmap(paths[2], mode='r', dtype='u1', shape=(159,197,149))
    return (lidar,far,near),occ


def reduce_all(frames):
    return [reduce_sensor(f) for f in frames]


def repeatability(folds,include_near,result):
    even,odd = [fuse(*fold, include_near=include_near) for fold in folds]
    both = even['valid'] & odd['valid']
    n = int(both.sum())
    if n<30:
        return dict(common=n,status='not_evaluated')
    gap = abs(even['mu_mm']-odd['mu_mm'])[both]
    combined = np.sqrt(even['variance_mm2']+odd['variance_mm2'] - 2*SYSTEMATIC**2)[both]
    return dict(common=n, full_valid=int((both & result['valid']).sum()),
                full_conflict=int((both & result['conflict']).sum()), median_gap_mm=float(np.median(gap)), p95_gap_mm=float(np.percentile(gap,95)),
                within_10=int((gap<=10).sum()),within_model_band=int((gap<=1.96*combined).sum()))


def describe(result,mask):
    valid = result['valid'] & mask
    conflict = result['conflict'] & mask
    def count(k):
        return int((mask & result[k]).sum())
    return dict(cells=int(mask.sum()),valid=count('valid'),conflict=count('conflict'),
                insufficient=int((mask & ~valid & ~conflict).sum()),
                valid_sources=np.bincount(result['sensor_bits'][valid],minlength=4).tolist(),
                near_disagrees=count('near_disagrees'), mismatch=count('mismatch'),
                occ_free=count('occ_free'), occ_above=count('occ_above'),
                mu_quartiles_mm=np.percentile(result['mu_mm'][valid],[25,50,75]).tolist() if valid.any() else [],
                sigma_median_mm=float(np.median(result['sigma_mm'][valid])) if valid.any() else None)


def main(root, out):
    out.mkdir(parents=True, exist_ok=False)
    start=time.monotonic()
    frames,occ=load_archive(root)
    ready=time.monotonic()
    sensors = reduce_all(frames)
    fused=time.monotonic()
    l,d,n = sensors
    blank=reduce_sensor(Frames(np.array([],int),np.array([],int),np.array([],float)))
    variants=[fuse(l,blank,blank),fuse(blank,d,blank),fuse(l,d,blank),fuse(blank,blank,n,include_near=True)]
    metrics=dict(inputs=INPUTS,frame_cells=[len(f.cell) for f in frames],
                 single_and_joint_valid={k:int(v['valid'].sum()) for k,v in zip(
                     ['lidar','depth','joint_before_near','near_alone'],variants)})
    folds=[reduce_all([f.select((f.stamp//BLOCK_NS)%2==p) for f in frames]) for p in (0,1)]
    for name,include_near in [('strict', False),('joint', True)]:
        result=fuse(*sensors, include_near=include_near)
        result.update(compare_occ(result,occ))
        result['schema']='p3_elevation_v0'
        result['mode']=name
        result['source_sha256']=np.array(list(INPUTS.values()))
        np.savez_compressed(out/(name+'.npz'),**result)
        metrics[name]=describe(result,np.ones(SHAPE,bool))
        metrics[name]['repeatability']=repeatability(folds,include_near,result)
    (out/'summary.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
    print(json.dumps(metrics,ensure_ascii=False))
    print('load_s',ready-start,'fusion_s',fused-ready,'total_s',time.monotonic()-start)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    main(args.archive,args.output)
