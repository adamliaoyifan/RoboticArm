import numpy as np, glob, os, collections
from rclpy.serialization import deserialize_message
from uld_occ_observer.srv import ReadCells
NZ,NY,NX=74,99,75
OUT='/home/adamliao/work/elfin_humble_ws/docs/status/evidence/lidar_progress_review/20261207/claude_viz/'
def npys(run):
    return sorted(glob.glob('/tmp/box4/review_check/maps/%s/map*_states.npy' % run),
                  key=lambda p:int(''.join(c for c in os.path.basename(p) if c.isdigit())))
run='/home/adamliao/work/elfin_humble_ws/docs/status/evidence/five_box_mixed_closed_loop/20261205/n5_declared_06'
order=[]; pages=collections.defaultdict(list)
for p in sorted(glob.glob(run+'/driver/*_observer_read_cells_response.cdr')):
    o=deserialize_message(open(p,'rb').read(), ReadCells.Response)
    k=(o.identity.epoch,o.identity.map_revision,o.identity.observed_revision)
    if k not in pages: order.append(k)
    pages[k].append((o.next_cursor,bytes(o.states)))
    if len(pages[order[0]])>=9: break
prod=np.frombuffer(b''.join(b for _,b in sorted(pages[order[0]])),dtype=np.uint8)
assert len(prod)==NZ*NY*NX
maps={'A_camera_only_single_view_1205':prod,
      'B_fused_survey_v2_1201':np.load(npys('campaign02')[0]),
      'C_fused_survey_v2_1206':np.load(npys('obs_lidar_10hz_01')[-1]),
      'D_lidar_only_no_flip_1207':np.load(npys('obs_lidar_only_static_01')[-1]),
      'E_lidar_only_flip_1207':np.load(npys('lidar_only_v2_depthskip_02')[-1])}
np.savez_compressed(OUT+'map_states.npz', **maps)
votes=np.zeros(NZ*NY*NX,int)
for r in ('obs_lidar_10hz_01','campaign02','obs_lidar_only_static_01','obs_lidar_only_stage2_01','lidar_only_v2_depthskip_01','lidar_only_v2_depthskip_02'):
    votes+=(np.load(npys(r)[-1] if r!='campaign02' else npys(r)[0])==2)
W=((votes.reshape(NZ,NY,NX)>=3)&(np.arange(NZ)[:,None,None]>0)).reshape(-1)
np.savez_compressed(OUT+'structure_reference.npz', W=W, votes=votes)
print('structure reference cells:', int(W.sum()))
print({k:int((v==0).sum()) for k,v in maps.items()})
L=np.load('/tmp/box4/account_exact_lidar.npz'); C=np.load('/tmp/box4/account_exact_camera.npz')
T=np.load('/tmp/box4/trace_lidar.npz')
d=np.load('/tmp/box4/rays_lidar.npz'); P=d['points']; offs=d['offsets']; O=d['origins']; S=d['stamps']
cnt=np.array([int(((P[offs[i]:offs[i+1],1]>0.955)&(P[offs[i]:offs[i+1],1]<0.975)&(P[offs[i]:offs[i+1],0]<0.755)).sum()) for i in range(len(O))])
fi=int(np.argmax(cnt))
print('wall-layer endpoints per frame: max', int(cnt[fi]), 'median', int(np.median(cnt)))
E=P[offs[fi]:offs[fi+1]].astype(np.float64)
dc=np.load('/tmp/box4/rays_camera.npz'); Pc=dc['points']
np.savez_compressed(OUT+'wall_accounting.npz',
    lidar_hit=L['hitf'][:,97,:], lidar_touched=L['crossf'][:,97,:], lidar_L=L['L'][:,97,:],
    cam_hit=C['hitf'][:,97,:], cam_touched=C['crossf'][:,97,:],
    lidar_maxrun=T['maxrun'], trace=T['trace'], stamps_s=S/1e9, hole_cell=T['hole_cell'], occ_cell=T['occ_cell'],
    frame_origin=O[fi], frame_stamp_s=S[fi]/1e9, frame_wall_hits=np.floor((E[(E[:,1]>0.955)&(E[:,1]<0.975)&(E[:,0]<0.755)]-np.array([-0.745,-0.985,0.53]))/0.02).astype(np.int16),
    frame_rays_x=E[(E[:,1]>0.90)&(E[:,0]>-0.25)&(E[:,0]<0.12)][:,0].astype(np.float32), frame_rays_y=E[(E[:,1]>0.90)&(E[:,0]>-0.25)&(E[:,0]<0.12)][:,1].astype(np.float32),
    frame_rays_z=E[(E[:,1]>0.90)&(E[:,0]>-0.25)&(E[:,0]<0.12)][:,2].astype(np.float32),
    n_frames_lidar=len(O), n_frames_camera=int(C['n']),
    lidar_far_x=P[(P[:,0]>0.60)&(P[:,0]<0.80)][:,0].astype(np.float32),
    camera_far_x=Pc[(Pc[:,0]>0.60)&(Pc[:,0]<0.80)][:,0].astype(np.float32))
print('lattice frame', fi, 'stamp %.2f s' % (S[fi]/1e9), 'origin', np.round(O[fi],3), 'wall-layer endpoints', int(((E[:,1]>0.955)&(E[:,1]<0.975)&(E[:,0]<0.755)).sum()))
