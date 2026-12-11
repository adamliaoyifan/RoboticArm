"""Score all models on the same frozen admitted real-bag acquisitions."""
import gzip
import json
import struct
import sys
import numpy as np
import yaml
from occupancy_hysteresis_replay import ROOT,OUT,MODELS,Native,module,write_json


def frames(path):
    with gzip.open(path,'rb') as f:
        while True:
            header=f.read(20)
            if not header:return
            stamp,revision,n=struct.unpack('<QQI',header)
            origin=np.frombuffer(f.read(24),dtype='<f8')
            points=np.frombuffer(f.read(n*24),dtype='<f8').reshape(n,3)
            labels=np.frombuffer(f.read(n),dtype='uint8').copy()
            labels[points[:,2]>=2.0]=1
            yield stamp,revision,origin,points,labels


def save(native,path):
    np.savez_compressed(path,states=native.states,odds=native.odds,sources=native.sources)


def projected(states):
    # Native volumes are [z,y,x]; geometry coordinates are container absolute.
    occupied=states==2
    indices=np.max(np.where(occupied,np.arange(states.shape[0])[:,None,None],-1),axis=0)
    top=np.where(indices>=0,.53+(indices+1)*.01,np.nan)
    column=np.where(occupied.any(axis=0),3,np.where((states==1).any(axis=0),2,0))
    return column,top


def main(bag_name):
    work=OUT/bag_name
    manifest=json.loads((work/'capture.json').read_text())
    assert not manifest['missing_integrated_stamps']
    params=yaml.safe_load((work/'observer.yaml').read_text())['/**']['ros__parameters']
    desc=json.loads(yaml.safe_load(open(params['geometry_file']))['descriptor_json'])
    conf=yaml.safe_load(open(params['config_file']))
    c=desc['chamfer'];geometry_values=[desc['length'],desc['width'],desc['floor_z'],desc['ceiling_z'],1,c['floor_y'],c['wall_y'],c['wall_z']]
    expected={r['stamp_ns']:r for r in manifest['frames']}
    scoring=module('hys_scoring',ROOT/'docs/status/evidence/lidar_dual_gating/20261209/build_evidence.py')
    result={}
    for name,threshold in MODELS.items():
        native=Native(geometry_values,conf['resolution_m'],threshold)
        peak_saved=False;keys=0;flips=0;count=0
        for stamp,rev,origin,points,labels in frames(work/'frames.bin.gz'):
            counters=native.step(origin,points,labels);flips+=counters[2];count+=1
            record=expected[stamp];keys+=counters[:2]==[record['hit_keys'],record['free_keys']]
            if bag_name.endswith('5') and not peak_saved and stamp>=manifest['peak_stamp_ns']:
                save(native,work/f'{name}_peak.npz');peak_saved=True
        save(native,work/f'{name}_end.npz')
        result[name]=dict(frames=count,receipt_key_matches=keys,total_flips=flips,normalized_sha256=native.digest())
        native.close()
        print(name,result[name],flush=True)
    stages=['peak','end'] if bag_name.endswith('5') else ['end']
    for stage in stages:
        baseline=np.load(work/f'M0_{stage}.npz')['states']
        b_column,b_top=projected(baseline)
        masks,medians,aisle=scoring.fixed_masks(b_column,b_top)
        base_tops=np.max(np.where(baseline==2,np.arange(baseline.shape[0])[:,None,None],-1),axis=0)
        mask=np.logical_or.reduce(list(masks.values()))
        below=(np.arange(baseline.shape[0])[:,None,None]<base_tops)&mask[None,:,:]
        for name in MODELS:
            states=np.load(work/f'{name}_{stage}.npz')['states']
            column,top=projected(states)
            metrics=scoring.roi_metrics(column,top,masks,medians,aisle,b_column)
            metrics['under_box_unknown_to_occupied']=int(np.count_nonzero(below&(baseline==0)&(states==2)))
            metrics['all_rois_evaluated']=all(v['columns']>=20 and v['cavity_or_drop_ratio'] is not None for v in metrics['rois'].values())
            result[name][stage]=metrics
    write_json(work/'ablation.json',result)
if __name__=='__main__':main(sys.argv[1])
