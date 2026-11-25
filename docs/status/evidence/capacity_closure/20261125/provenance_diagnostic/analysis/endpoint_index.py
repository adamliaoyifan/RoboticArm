"""Index actual integrated endpoint evidence; no physical-reflector inference."""
import argparse,collections,gzip,hashlib,json
from pathlib import Path
import numpy as np
import yaml

def sha(path):
 h=hashlib.sha256()
 with path.open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()

def main():
 p=argparse.ArgumentParser();p.add_argument('--capture',type=Path,required=True)
 p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 a.output.mkdir(exist_ok=False)
 summary=yaml.safe_load((a.capture/'summary.yaml').read_text())
 assert summary['schema']=='observer-bottom-layer-evidence-v1' and summary['complete'],summary
 raw=a.capture/'observations.yaml';assert raw.stat().st_size==summary['bytes']
 counts=collections.Counter();sensors=collections.Counter();columns=collections.Counter()
 geometry=set();endpoints=0;maxerror=0.;minimum=None;maximum=None
 with raw.open() as stream,gzip.open(a.output/'endpoints.jsonl.gz','wt') as out:
  for row in yaml.load_all(stream,Loader=yaml.CSafeLoader):
   counts[row['status']]+=1;sensors[row['sensor_id']]+=1
   geometry.add((row['geometry_hash'],row['config_digest'],row['epoch']))
   hits=row['bottom_layer_endpoints']
   assert row['status']=='INTEGRATED' or not hits
   if not hits:continue
   rotation=np.asarray(row['rotation']).reshape(3,3);translation=np.asarray(row['translation'])
   for hit in hits:
    point=np.asarray(hit['container_xyz']);source=np.asarray(hit['source_xyz'])
    error=float(np.linalg.norm(rotation@source+translation-point));maxerror=max(maxerror,error)
    assert error<1e-9 and hit['cell'][2]==0
    relative=float(point[2]-summary['floor_z_container'])
    assert -1e-9<=relative<=summary['resolution_m']+1e-9
    minimum=relative if minimum is None else min(minimum,relative)
    maximum=relative if maximum is None else max(maximum,relative)
    columns[tuple(hit['cell'])]+=1;endpoints+=1
    data={k:row[k] for k in ('sensor_id','observation_id','input_stamp_ns','optical_frame','clock_domain','epoch','map_revision','observed_revision','observation_sha256','tf_stamp_ns','rotation','translation')}
    data.update(hit,relative_floor_height_m=relative)
    out.write(json.dumps(data,separators=(',',':'))+'\n')
 assert sum(counts.values())==summary['records'] and endpoints==summary['endpoints']
 assert counts['INTEGRATED']==summary['integrated']
 report=dict(capture_summary=summary,statuses=dict(counts),sensors=dict(sensors),
  geometry_identities=sorted(geometry),endpoint_count=endpoints,distinct_columns=len(columns),
  max_transform_residual_m=maxerror,min_height_m=minimum,max_height_m=maximum,
  columns=[dict(cell=k,endpoints=v) for k,v in sorted(columns.items())],
  inputs={str(p):sha(p) for p in (raw,a.capture/'summary.yaml')},
  scope='integrated source endpoints; not point-level log-odds updates or physical source proof')
 (a.output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({k:v for k,v in report.items() if k not in ('columns','inputs','capture_summary')}))
if __name__=='__main__':main()
