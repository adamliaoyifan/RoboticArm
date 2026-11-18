import json,sys
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
sys.path.insert(0,'scripts/production')
from packing_diagnosis.evidence import driver_message
A=Path('docs/status/evidence/final_qualification/20261119/claude_g7/capacity-2');d=json.loads((A/'driver/manifest.json').read_text());row=next(r for r in d['records'] if r['file'].endswith('_failure_rgb.cdr'));m=driver_message(A,row);raw=np.frombuffer(bytes(m.data),dtype=np.uint8).reshape(m.height,m.step);channels=3 if m.encoding.lower() in ('bgr8','rgb8') else 4;pixels=raw[:,:m.width*channels].reshape(m.height,m.width,channels)[:,:,:3]
if m.encoding.lower().startswith('bgr'):pixels=pixels[:,:,::-1]
img=Image.fromarray(pixels);img.save(Path(__file__).with_name('failure_rgb.png'));print(dict(encoding=m.encoding,width=m.width,height=m.height,stamp_sec=m.header.stamp.sec,stamp_nanosec=m.header.stamp.nanosec,sha256=row['sha256']))
