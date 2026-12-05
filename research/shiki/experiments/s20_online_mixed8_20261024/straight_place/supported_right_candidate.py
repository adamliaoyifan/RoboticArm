"""Geometric projected support audit; not a physical settling/COM certificate."""
import numpy as np


def propose(dimensions,static_boxes,previous,gap=.03):
    dims=np.asarray(dimensions,float)
    supports=[next(v for v in static_boxes if v['id']==name) for name in ('Base_11','Base_12')]
    heights=[s['pos'][2]+s['dims'][2] for s in supports]
    if max(heights)-min(heights)>.002:
        raise ValueError('Right-middle placement requires coplanar declared support tops')
    lo=max(s['pos'][0] for s in supports)
    hi=min(s['pos'][0]+s['dims'][0] for s in supports)
    depth=(lo+hi-dims[0])/2
    lateral=min(s['pos'][1] for s in supports)+.02
    if previous:
        lateral=min(v.pos[1]-dims[1]-gap for v in previous)
    if lateral<min(s['pos'][1] for s in supports)+.01:
        raise ValueError('Required neighbor clearance leaves insufficient outer support margin')
    z=max(s['pos'][2]+s['dims'][2] for s in supports)
    return [float(depth),float(lateral),float(z)]


def support_audit(pos,dims,static_boxes):
    pos=np.asarray(pos);dims=np.asarray(dims);center=pos[:2]+dims[:2]/2
    patches=[]
    for s in static_boxes:
        if abs(s['pos'][2]+s['dims'][2]-pos[2])>1e-5:continue
        lo=np.maximum(pos[:2],s['pos'][:2]);hi=np.minimum(pos[:2]+dims[:2],np.array(s['pos'][:2])+s['dims'][:2])
        area=float(np.prod(np.maximum(hi-lo,0.)))
        if area>0:patches.append(dict(id=s['id'],projected_area_m2=area))
    return dict(center_xy_m=center.tolist(),projected_support_fraction=sum(v['projected_area_m2'] for v in patches)/float(np.prod(dims[:2])),
        support_patches=patches,limitation='Projected overlap only: no actual bottom contact, friction, cardboard stiffness, measured COM or settling validation')
