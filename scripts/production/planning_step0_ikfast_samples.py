"""Freeze measured-model joint poses and all certified PLACE sample rows."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from connection_backend_replay import payload
from connection_replay_inputs import boundary_bytes


def main():
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import ValidateRouteV2
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--inputs',type=Path,required=True);p.add_argument('--archive',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(exist_ok=False,parents=True)
    m=json.loads((a.inputs/'manifest.json').read_text());urdf,srdf=(payload(a.inputs,m[k]) for k in ('urdf','srdf'))
    (a.output/'robot.urdf').write_bytes(urdf);(a.output/'robot.srdf').write_bytes(srdf)
    xml=ET.fromstring(urdf);bounds=[]
    for i in range(1,7):
        limit=xml.find(f"joint[@name='elfin_joint{i}']/limit")
        bounds.append((float(limit.get('lower')),float(limit.get('upper'))))
    limits=np.array(bounds);rng=np.random.default_rng(0);samples={};provenance={}
    for i,q in enumerate(rng.uniform(limits[:,0],limits[:,1],(1000,6))):samples[f'random_{i}']=q
    for i,q in enumerate(rng.uniform(limits[:,0],limits[:,1],(200,6))):
        if i<100:q[i%6]=limits[i%6,(i//6)%2] + (1 if (i//6)%2==0 else -1)*1e-9
        else:q[4]=1e-8*(-1 if i%2 else 1)
        samples[f'boundary_{i}']=q
    # Preserve every raw joint value; only exactly repeated six-tuples share storage.
    unique={};counts={}
    for seed in range(3):
        for variant in ('A','B'):
            folder=a.archive/f'seed{seed}_{variant}'/'prepare';pending=None;n=0
            for line in (folder/'boundaries.jsonl').read_text().splitlines():
                r=json.loads(line)
                if r['boundary']=='certification_request':pending=r
                elif r['boundary']=='certification_response':
                    result=deserialize_message(boundary_bytes(folder,r),ValidateRouteV2.Response)
                    if not result.all_valid:continue
                    q=deserialize_message(boundary_bytes(folder,pending),ValidateRouteV2.Request)
                    for leg in q.legs:
                        if leg.edge_id not in ('place_release','place_retreat'):continue
                        points=[tuple(leg.sample_positions_flat[i:i+6]) for i in range(0,len(leg.sample_positions_flat),6)]
                        points.extend(tuple(p.positions) for p in leg.knots.points)
                        for joints in points:
                            n+=1
                            if joints not in unique:
                                name=f'history_{len(unique)}';unique[joints]=name;samples[name]=joints
                            name=unique[joints];sources=provenance.setdefault(name,set());sources.add((seed,variant,leg.edge_id))
            counts[f'seed{seed}_{variant}']=n
    with (a.output/'samples.tsv').open('w') as f:
        for name,q in samples.items():f.write(name+'\t'+'\t'.join(format(float(x),'.17g') for x in q)+'\n')
    (a.output/'manifest.json').write_text(json.dumps(dict(seed=0,model_sha256=hashlib.sha256(urdf+srdf).hexdigest(),
        limits=bounds,random=1000,boundary=200,boundary_definition='100 limits minus 1e-9;100 wrist J5 near zero; not collision-free whole-arm poses',
        historical_unique=len(unique),historical_occurrences=counts,historical_sources={k:sorted(v) for k,v in provenance.items()},
        samples_sha256=hashlib.sha256((a.output/'samples.tsv').read_bytes()).hexdigest(),execution_authorized=False),indent=2)+'\n')
    print(json.dumps(dict(samples=len(samples),historical_unique=len(unique),historical_occurrences=counts)),flush=True)

if __name__=='__main__':main()
