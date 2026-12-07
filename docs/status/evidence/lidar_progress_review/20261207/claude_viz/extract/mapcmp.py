import numpy as np, glob, os, collections, sys
from rclpy.serialization import deserialize_message
from uld_occ_observer.srv import ReadCells
NZ, NY, NX = 74, 99, 75
X0, Y0, Z0 = -0.745, -0.985, 0.53
def last_npy(run):
    fs=sorted(glob.glob('/tmp/box4/review_check/maps/%s/map*_states.npy' % run), key=lambda p:int(''.join(c for c in os.path.basename(p) if c.isdigit())))
    return np.load(fs[-1]).reshape(NZ, NY, NX), fs
def first_npy(run):
    fs=sorted(glob.glob('/tmp/box4/review_check/maps/%s/map*_states.npy' % run), key=lambda p:int(''.join(c for c in os.path.basename(p) if c.isdigit())))
    return np.load(fs[0]).reshape(NZ, NY, NX), fs
def decode_first(run):
    order=[]; pages=collections.defaultdict(list)
    for p in sorted(glob.glob(run+'/driver/*_observer_read_cells_response.cdr')):
        o=deserialize_message(open(p,'rb').read(), ReadCells.Response)
        k=(o.identity.epoch,o.identity.map_revision,o.identity.observed_revision)
        if k not in pages: order.append(k)
        pages[k].append((o.next_cursor,bytes(o.states)))
        if len(order)>=1 and len(pages[order[0]])>=9: break
    s=np.frombuffer(b''.join(b for _,b in sorted(pages[order[0]])),dtype=np.uint8)
    return s.reshape(NZ,NY,NX), order[0]
maps={}
for r in ['obs_lidar_10hz_01','obs_lidar_only_static_01','obs_lidar_only_stage2_01','lidar_only_v2_depthskip_01','lidar_only_v2_depthskip_02','lidar_only_t3_01']:
    maps[r]=last_npy(r)[0]
maps['campaign02_first']=first_npy('campaign02')[0]
prod,k=decode_first('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/five_box_mixed_closed_loop/20261205/n5_declared_06')
maps['prod_rgbd_1205']=prod
print('prod first map identity (epoch,map_rev,obs_rev):',k)
z=np.arange(NZ)*0.02+Z0+0.01; x=np.arange(NX)*0.02+X0+0.01; y=np.arange(NY)*0.02+Y0+0.01
Z,Yg,Xg=np.meshgrid(z,y,x,indexing="ij")
door_top=(Xg<-0.145)&(Z>=1.73)
deep=Xg>0.25
low=Z<0.89
survey=['obs_lidar_10hz_01','campaign02_first','obs_lidar_only_static_01','obs_lidar_only_stage2_01','lidar_only_v2_depthskip_01','lidar_only_v2_depthskip_02']
votes=sum((maps[r]==2).astype(int) for r in survey)
W=(votes>=3)&(np.arange(NZ)[:,None,None]>0)
print('structure reference W: %d cells (occupied in >=3 of 6 survey-end maps, layers>=1)' % int(W.sum()))
# 6-neighbour unknown-adjacent-to-occupied
def adj_occ(o):
    a=np.zeros_like(o)
    for ax in range(3):
        for sh in (1,-1):
            s=np.roll(o,sh,axis=ax)
            if sh==1: sl=[slice(None)]*3; sl[ax]=0; s[tuple(sl)]=False
            else: sl=[slice(None)]*3; sl[ax]=-1; s[tuple(sl)]=False
            a|=s
    return a
hdr='%-24s %7s %6s %6s %6s %7s %6s %7s %7s %7s %7s %7s'
print(hdr % ('map','unknown','occ','allfr','doorTop','deepUn','lowUn','W_seen','W_unk','W_free','occNotW','gapUnk'))
for name,m in maps.items():
    act=m!=3; free=m==1; unk=m==0; occ=m==2
    cols=act.any(axis=0); allfree=int((((free|~act).all(axis=0))&cols).sum())
    print(hdr % (name[:24], int(unk.sum()), int(occ.sum()), allfree, int((unk&door_top).sum()), int((unk&deep&~door_top).sum()), int((unk&low&~door_top).sum()),
          '%.3f'%((occ&W).sum()/W.sum()), int((unk&W).sum()), int((free&W).sum()), int((occ&~W).sum()), int((unk&adj_occ(occ)).sum())))

print()
print('--- structure cells marked FREE (holes in the walls): where, and is the wall still next to them?')
for name in ['obs_lidar_10hz_01','campaign02_first','obs_lidar_only_stage2_01','lidar_only_v2_depthskip_02','lidar_only_t3_01']:
    m=maps[name]; free=m==1; occ=m==2
    hf=free&W
    n_occ_nb=adj_occ(occ)
    zs,xs,ys=np.nonzero(hf)
    xc=X0+0.02*(xs+0.5); yc=Y0+0.02*(ys+0.5); zc=Z0+0.02*(zs+0.5)
    # classify by nearest wall: x near -0.745 (robot side), x near +0.755 (far wall), y near +-0.985 (side walls), else
    side=[]
    for a,b,c in zip(xc,yc,zc):
        side.append('x-' if a<-0.6 else ('x+' if a>0.6 else ('y-' if b<-0.8 else ('y+' if b>0.8 else ('z+' if c>1.9 else ('z-0.53' if c<0.57 else 'inner'))))))
    cnt=collections.Counter(side)
    print('  %-26s holes=%4d | occupied neighbour: %4d | isolated: %3d | by side: %s | z-range %.2f..%.2f' % (name, int(hf.sum()), int((hf&n_occ_nb).sum()), int((hf&~n_occ_nb).sum()), dict(cnt.most_common(7)), zc.min() if len(zc) else 0, zc.max() if len(zc) else 0))
print()
print('--- same, for pure lidar: reference structure cells UNKNOWN (never hit, never crossed)')
for name in ['obs_lidar_only_stage2_01','lidar_only_v2_depthskip_02','lidar_only_t3_01']:
    m=maps[name]; unk=m==0
    hu=unk&W; zs,xs,ys=np.nonzero(hu); zc=Z0+0.02*(zs+0.5); xc=X0+0.02*(xs+0.5); yc=Y0+0.02*(ys+0.5)
    side=collections.Counter(('x-' if a<-0.6 else 'x+' if a>0.6 else 'y-' if b<-0.8 else 'y+' if b>0.8 else 'z+' if c>1.9 else 'inner') for a,b,c in zip(xc,yc,zc))
    print('  %-26s unknown structure=%4d by side: %s' % (name, int(hu.sum()), dict(side.most_common(6))))
