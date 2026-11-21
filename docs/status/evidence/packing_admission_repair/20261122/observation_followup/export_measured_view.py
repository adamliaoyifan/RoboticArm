#!/usr/bin/env python3
"""Export actual archived RGB/depth; overlay geometry only on qualified depth."""
import hashlib
import json
from pathlib import Path
import sqlite3

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

ROOT=Path(__file__).resolve().parent
RUN=Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')


def main():
    foreground=json.loads((ROOT/'foreground_and_mask.json').read_text())
    stamp=foreground['stamp_ns']
    projection=json.loads((ROOT/'unknown_camera_projection.json').read_text())
    view=next(row for row in projection['frames'] if row['stamp_ns']==stamp)
    wanted=('/luggage/preprocessed/camera/depth/image','/luggage/preprocessed/camera/color/image')
    images={}
    seen=set()
    for path in sorted((RUN/'sensor_window').glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as connection:
            topics={tid:name for tid,name in connection.execute('select id,name from topics')}
            for tid,name in topics.items():
                if name not in wanted:
                    continue
                for row,raw in connection.execute('select id,data from messages where topic_id=? order by timestamp',(tid,)):
                    digest=hashlib.sha256(raw).hexdigest()
                    if digest in seen:
                        continue
                    seen.add(digest)
                    message=deserialize_message(raw,Image)
                    actual=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
                    if actual==stamp:
                        assert name not in images
                        images[name]=(message,dict(bag=str(path),message_row=row,cdr_sha256=digest,
                            stamp_ns=actual,frame=message.header.frame_id,encoding=message.encoding,
                            width=message.width,height=message.height,step=message.step))
    depth,depth_source=images[wanted[0]]
    assert depth.header.frame_id==view['camera_info']['frame']
    assert (depth.width,depth.height)==(view['camera_info']['width'],view['camera_info']['height'])
    if depth.encoding in ('16UC1','mono16'):
        dtype='>u2' if depth.is_bigendian else '<u2'
        values=np.ndarray((depth.height,depth.width),dtype=dtype,buffer=depth.data,strides=(depth.step,2)).astype(float)*.001
    elif depth.encoding=='32FC1':
        dtype='>f4' if depth.is_bigendian else '<f4'
        values=np.ndarray((depth.height,depth.width),dtype=dtype,buffer=depth.data,strides=(depth.step,4)).astype(float)
    else:
        raise ValueError('UNSUPPORTED_ARCHIVED_DEPTH_ENCODING:'+depth.encoding)
    fig,plots=plt.subplots(1,2,figsize=(13,4.5),layout='constrained')
    color_source=None
    if wanted[1] in images:
        color,color_source=images[wanted[1]]
        assert color.encoding in ('rgb8','bgr8')
        colors=np.ndarray((color.height,color.width,3),dtype=np.uint8,buffer=color.data,
                          strides=(color.step,3,1))
        plots[0].imshow(colors[:,:,::-1] if color.encoding=='bgr8' else colors)
        plots[0].set_title('Measured RGB, same acquisition stamp\nNo geometry overlay or registration claim')
    else:
        plots[0].text(.1,.5,'Exact-stamp RGB not retained')
    image=plots[1].imshow(np.ma.masked_where(~np.isfinite(values)|(values<=0),values),
                          vmin=.5,vmax=3.,cmap='viridis')
    points=np.asarray([cell['center_pixel'] for cell in view['cells'] if cell['center_inside']])
    plots[1].scatter(points[:,0],points[:,1],s=8,facecolors='none',edgecolors='#ff823c',linewidths=.5)
    plots[1].set_title('Measured depth (m), projected unknown centres\nProjection is not free-space evidence')
    plots[1].set_xlim(0,depth.width);plots[1].set_ylim(depth.height,0)
    fig.colorbar(image,ax=plots[1],label='Measured optical Z (m)')
    fig.suptitle('G11 aperture acquisition '+str(stamp/1e9)+' s')
    fig.savefig(ROOT/'aperture_measured_view.png',dpi=150)
    (ROOT/'measured_view_sources.json').write_text(json.dumps(dict(depth=depth_source,
        color=color_source,unknown_center_overlay_count=len(points),scene_truth_used=False),indent=2)+'\n')
    print(json.dumps(dict(stamp_ns=stamp,depth_encoding=depth.encoding,exact_stamp_rgb=color_source is not None)))


if __name__=='__main__':
    main()
