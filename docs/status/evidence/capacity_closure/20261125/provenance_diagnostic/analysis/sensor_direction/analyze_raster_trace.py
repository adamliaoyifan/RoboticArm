"""Separate first-pass range error, projection error and second-pass sampling."""
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'raster_trace01'
spec=importlib.util.spec_from_file_location('geometry',ROOT/'measure_projection_control.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def camera_truth(camera, uv, floor, flip_y=False):
    view=np.array(camera['view']).reshape(4,4)
    projection=np.array(camera['projection']).reshape(4,4)
    inverse=np.linalg.inv(view)
    x=(2*uv[...,0]-1)/projection[0,0]
    y=(2*uv[...,1]-1)/projection[1,1]
    if flip_y:y=-y
    local=np.stack([x,y,-np.ones_like(x)],axis=-1)
    world=local@inverse[:3,:3].T
    world/=np.linalg.norm(world,axis=-1)[...,None]
    return m.plane(inverse[:3,3],world,floor,np.array([10.,10.])),world,inverse[:3,3]


def summarize(values):
    values=np.asarray(values)
    if not values.size:
        return dict(count=0,status='not_evaluated',max=None,p50=None,p99=None)
    return dict(count=values.size,max=float(np.max(np.abs(values))),
        p50=float(np.quantile(np.abs(values),.5)),p99=float(np.quantile(np.abs(values),.99)))


def analyze(case):
    folder=OUT/case
    source=ROOT/'projection_control01'/case
    a=m.frames(folder);b=m.frames(source)
    parity=[bool(np.array_equal(x[1],y[1]) and np.array_equal(x[0][x[1]],y[0][y[1]])) for x,y in zip(a,b)]
    assert len(parity)==3 and all(parity),'readback changed output'
    pose,rotation,floor,truth,known,_,h,v=m.scene(folder)
    shape=h.shape
    rows=[]
    ray_details=[]
    for index in range(3):
        path=OUT/(case+'_textures')/f'camera{index}.json'
        camera=json.loads(path.read_text())
        w,ht=camera['width'],camera['height']
        pixels=np.memmap(path.with_suffix('.rgb32f'),dtype='<f4',mode='r',shape=(ht,w,3))
        # Retain both readback conventions. The declared OpenGL UV convention
        # is tested by comparing actual output samples, not chosen per ray.
        ys,xs=np.meshgrid(np.arange(16,ht,32),np.arange(16,w,32),indexing='ij')
        uv=np.stack([(xs+.5)/w,(ys+.5)/ht],axis=-1)
        measured=pixels[ys,xs,0].astype(float)
        conventions=[]
        for flip in (False,True):
            expected,_,_=camera_truth(camera,uv,floor,flip)
            good=np.isfinite(measured)&np.isfinite(expected)&(expected>=.1)&(expected<=40)
            conventions.append(dict(flip_y=flip,range_error=summarize(measured[good]-expected[good])))
        # The three source cameras partition the horizontal scan in equal FOVs.
        theta=np.pi/3
        progress=h+np.pi
        camera_index=np.minimum((progress/(2*theta)).astype(int),2)
        select=camera_index==index
        delta=progress-2*theta*index-theta
        tx,ty=camera['tan_half_fov']
        uv=np.stack([.5-np.tan(delta)/(2*tx),.5-np.tan(v)/(2*ty*np.cos(delta))],axis=-1)
        uv=np.clip(uv,0,1).astype(np.float32)
        c=np.clip(np.floor(uv*np.array([w,ht],dtype=np.float32)),1,np.array([w-2,ht-2])).astype(int)
        inv=[]
        texture_errors=[]
        for dy in (-1,0,1):
            for dx in (-1,0,1):
                sx,sy=c[...,0]+dx,c[...,1]+dy
                values=pixels[sy,sx,0].astype(np.float32)
                sample=np.stack([(sx+.5)/w,(sy+.5)/ht],axis=-1).astype(np.float32)
                ray=np.concatenate([(2*sample-1)*np.array([tx,ty],dtype=np.float32),np.ones((*shape,1),dtype=np.float32)],axis=-1)
                z=1/np.linalg.norm(ray,axis=-1)
                with np.errstate(invalid='ignore',divide='ignore'):
                    inv.append(1/(values*z))
                # Ogre render-target readback is top-down relative to its
                # logical camera projection. Both alternatives are reported
                # above; verify registration across all cameras, not per ray.
                expected,_,_=camera_truth(camera,sample.astype(float),floor,True)
                texture_errors.append(values.astype(float)-expected)
        inv=np.stack(inv,axis=-1)
        slope_x=.5*(inv[...,5]-inv[...,3]);slope_y=.5*(inv[...,7]-inv[...,1])
        offset=uv*np.array([w,ht],dtype=np.float32)-c.astype(np.float32)-.5
        inverse=inv[...,4]+slope_x*offset[...,0]+slope_y*offset[...,1]
        ray=np.concatenate([(2*uv-1)*np.array([tx,ty],dtype=np.float32),np.ones((*shape,1),dtype=np.float32)],axis=-1)
        with np.errstate(invalid='ignore',divide='ignore'):
            replay=np.linalg.norm(ray,axis=-1)/inverse
        expected,direction,origin=camera_truth(camera,uv.astype(float),floor,True)
        observed=np.linalg.norm(a[0][0].astype(float),axis=-1)
        coplanar=np.isfinite(inv).all(axis=-1)
        for j in range(3):
            for i in range(3):
                expected_inverse=inv[...,4]+slope_x*(i-1)+slope_y*(j-1)
                coplanar &= np.abs(inv[...,j*3+i]-expected_inverse)<=32*np.finfo(np.float32).eps*np.max(inv,axis=-1)
        eligible=select&known&a[0][1]&np.isfinite(replay)&np.isfinite(expected)&coplanar
        texture_errors=np.stack(texture_errors,axis=-1)
        rows.append(dict(camera=index,texture_conventions=conventions,
            replay_vs_output=summarize(replay[eligible]-observed[eligible]),
            camera_truth_vs_nominal=summarize(expected[eligible]-truth[eligible]),
            texel_error_at_output_stencil=summarize(texture_errors[eligible][np.isfinite(texture_errors[eligible])]),
            origin=origin.tolist()))
        keys=[(8,80),(11,131),(11,228)] if case=='plane' else [(21,89)]
        for key in keys:
            if not select[key]:continue
            ray_details.append(dict(key=list(key),camera=index,uv=uv[key].tolist(),
                nominal_range=float(truth[key]),camera_range=float(expected[key]),
                observed_range=float(observed[key]),cpu_replay_range=float(replay[key]),
                texture_range_errors_m=texture_errors[key].tolist()))
    return dict(case=case,xyz_bit_parity=parity,cameras=rows,remaining_regression_rays=ray_details)


if __name__=='__main__':
    # Explicit matrix convention control: identity camera looks down -Z.
    camera=dict(view=np.eye(4).flatten().tolist(),projection=np.eye(4).flatten().tolist())
    distances,_,_=camera_truth(camera,np.array([[.5,.5],[.75,.5]]),-1.)
    assert np.allclose(distances,[1.,np.sqrt(1.25)])
    result=dict(analytic_control='pass',cases=[analyze(c) for c in ('plane','old_plane')],
        scored_units=0,product='not_evaluated')
    def serializable(value):
        if isinstance(value,dict):return {k:serializable(v) for k,v in value.items()}
        if isinstance(value,list):return [serializable(v) for v in value]
        if isinstance(value,float) and not np.isfinite(value):return str(value)
        return value
    result=serializable(result)  # Explicit inf/nan strings retain missing intersections.
    (OUT/'analysis.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result))
