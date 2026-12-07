"""Exact Amanatides-Woo traversal (octomap::computeRayKeys) restricted to the slab y in [y_lo, y_hi).
Per cell: number of frames with >=1 hit (endpoint in an ACTIVE cell) and frames with >=1 crossing.
Log-odds accumulate per frame exactly as the observer does (hit overrides the crossing of the same frame)."""
import sys, numpy as np
NZ,NY,NX=74,99,75; X0,Y0,Z0=-0.745,-0.985,0.53; RES=0.02
C0=np.array([X0,Y0,Z0]); HIT=np.log(0.7/0.3); MISS=np.log(0.4/0.6)
tag=sys.argv[1]; mapfile=sys.argv[2]; y_lo=float(sys.argv[3]); y_hi=float(sys.argv[4])
iy0=int((y_lo-Y0)/RES); iy1=int((y_hi-Y0)/RES)
d=np.load('/tmp/box4/rays_%s.npz' % tag); P=d['points']; offs=d['offsets']; O=d['origins']
M=np.load(mapfile).reshape(NZ,NY,NX); active=(M!=3)
hitf=np.zeros((NZ,NY,NX),np.int32); crossf=np.zeros((NZ,NY,NX),np.int32); L=np.zeros((NZ,NY,NX))
seen=np.zeros(NZ*NY*NX,bool); layer=np.zeros(NZ*NY*NX,bool)
layer3=np.zeros((NZ,NY,NX),bool); layer3[:,iy0:iy1,:]=True
n_active_hit_total=0
for fi in range(len(O)):
    E=P[offs[fi]:offs[fi+1]].astype(np.float64); o=O[fi]
    sel=(E[:,1]>y_lo)&(o[1]<y_lo)
    E=E[sel]
    if not len(E): continue
    # start at the entry into the slab
    U=E-o; Ln=np.linalg.norm(U,axis=1); U=U/Ln[:,None]
    with np.errstate(divide='ignore',invalid='ignore'):
        t0=(y_lo-o[1])/np.where(U[:,1]==0,1,U[:,1])
    t0=np.where(t0>0,t0,0.0)
    O2=o[None,:]+U*t0[:,None]
    L2=Ln-t0
    k0=np.floor((O2-C0)/RES).astype(int); k1=np.floor((E-C0)/RES).astype(int)
    step=np.sign(U).astype(int)
    with np.errstate(divide='ignore',invalid='ignore'):
        border=C0+(k0+0.5+0.5*step)*RES
        tm=np.where(step!=0,(border-O2)/np.where(U==0,1,U),np.inf)
        td=np.where(step!=0,RES/np.abs(np.where(U==0,1,U)),np.inf)
    cur=k0.copy(); alive=((k0!=k1).any(axis=1))&(L2>0)
    seen[:]=False
    for it in range(400):
        if not alive.any(): break
        idx=np.nonzero(alive)[0]
        dim=np.argmin(tm[idx],axis=1)
        sd=step[idx,dim]; cur[idx,dim]=cur[idx,dim]+sd; tm[idx,dim]=tm[idx,dim]+td[idx,dim]
        c=cur[idx]; ok=(c[:,0]>=0)&(c[:,0]<NX)&(c[:,1]>=iy0)&(c[:,1]<iy1)&(c[:,2]>=0)&(c[:,2]<NZ)
        cc=c[ok]; key=(cc[:,2]*NY+cc[:,1])*NX+cc[:,0]
        seen[key]=True
        alive[idx]=((cur[idx]!=k1[idx]).any(axis=1))&(tm[idx].min(axis=1)<=L2[idx])
    ek=np.floor((E-C0)/RES).astype(int)
    inb=((ek>=0)&(ek<np.array([NX,NY,NZ]))).all(axis=1)
    ek=ek[inb]
    if len(ek):
        act=active[ek[:,2],ek[:,1],ek[:,0]]; ek=ek[act]
        n_active_hit_total+=len(ek)
    hkey=(ek[:,2]*NY+ek[:,1])*NX+ek[:,0] if len(ek) else np.zeros(0,int)
    hu=np.unique(hkey)
    seen3=seen.reshape(NZ,NY,NX)&layer3
    crossf+=seen3
    if len(hu):
        hz=hu//(NY*NX); rr=hu%(NY*NX); hy=rr//NX; hx=rr%NX
        hitf[hz,hy,hx]+=1
        L[hz,hy,hx]+=HIT-MISS  # the crossing of this frame is cancelled, as the observer drops hit cells from the free list
    L+=np.where(seen3,MISS,0.0)
    np.clip(L,np.log(0.1192/0.8808),np.log(0.971/0.029),out=L)  # the store clamps after every frame
Lraw=L.copy()
np.savez('/tmp/box4/account_exact_%s.npz' % tag, L=L, Lraw=Lraw, hitf=hitf, crossf=crossf, n=len(O))
# compare with the map
reg=np.zeros((NZ,NY,NX),bool); reg[3:71,:,4:73]=True; reg&=active&layer3
pred=np.where(L==0,0,np.where(L>0,2,1))
import collections
print('==', tag, 'frames', len(O), 'slab layers', iy0, iy1-1)
for iy in range(iy0,iy1):
    r=reg[:,iy,:]; m=M[:,iy,:]; p=pred[:,iy,:]
    conf=collections.Counter(zip(m[r].tolist(),p[r].tolist())); tot=sum(conf.values())
    agree=sum(v for (a,b),v in conf.items() if a==b)
    hf=hitf[:,iy,:]; cf=crossf[:,iy,:]
    holes=r&(m==1); occ=r&(m==2)
    print('  layer %d: cells %d | map occ %d free %d unk %d | predicted==map %d (%.1f%%) | map->pred %s' % (iy,tot,int((r&(m==2)).sum()),int(holes.sum()),int((r&(m==0)).sum()),agree,100*agree/max(tot,1),dict(sorted(conf.items()))))
    if holes.any() and occ.any():
        print('     free cells: hit frames med %.0f cross frames med %.0f never hit %d | occupied: hit med %.0f cross med %.0f' % (np.median(hf[holes]),np.median(cf[holes]),int((holes&(hf==0)).sum()),np.median(hf[occ]),np.median(cf[occ])))
