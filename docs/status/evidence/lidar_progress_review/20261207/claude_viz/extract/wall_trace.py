"""Exact per-frame model of the store on the +y wall surface layer (layer 97): hit frames, crossed frames,
longest run of crossed-without-hit frames, and log-odds traces for example cells."""
import sys, numpy as np
NZ,NY,NX=74,99,75; X0,Y0,Z0=-0.745,-0.985,0.53; RES=0.02
C0=np.array([X0,Y0,Z0]); HIT=np.log(0.7/0.3); MISS=np.log(0.4/0.6); LMIN=np.log(0.1192/0.8808); LMAX=np.log(0.971/0.029)
tag=sys.argv[1]; mapfile=sys.argv[2]
IY=97; y_lo=0.955; y_hi=0.975
d=np.load('/tmp/box4/rays_%s.npz' % tag); P=d['points']; offs=d['offsets']; O=d['origins']; S=d['stamps']
M=np.load(mapfile).reshape(NZ,NY,NX); active=(M!=3); m=M[:,IY,:]
reg=np.zeros((NZ,NX),bool); reg[3:71,4:73]=True; reg&=(m!=3)
holes=np.nonzero(reg&(m==1)); occ=np.nonzero(reg&(m==2))
# example cells: a hole cell near the median of hit frames, and an occupied cell within 3 cells of it
A=np.load('/tmp/box4/account_exact_%s.npz' % tag); H0=A['hitf'][:,IY,:]
hz,hx=holes; med=np.median(H0[holes]); k=int(np.argmin(np.abs(H0[holes]-med))); hz,hx=int(hz[k]),int(hx[k])
oz,ox=occ; dist=(oz-hz)**2+(ox-hx)**2; j=int(np.argmin(dist)); oz,ox=int(oz[j]),int(ox[j])
L=np.zeros((NZ,NX)); hitf=np.zeros((NZ,NX),np.int32); crossf=np.zeros((NZ,NX),np.int32); run=np.zeros((NZ,NX),np.int32); maxrun=np.zeros((NZ,NX),np.int32)
trace=np.zeros((2,len(O)))
for fi in range(len(O)):
    E=P[offs[fi]:offs[fi+1]].astype(np.float64); o=O[fi]
    sel=(E[:,1]>y_lo)&(o[1]<y_lo); E=E[sel]
    seen=np.zeros(NZ*NX,bool)
    if len(E):
        U=E-o; Ln=np.linalg.norm(U,axis=1); U=U/Ln[:,None]
        with np.errstate(divide='ignore',invalid='ignore'): t0=(y_lo-o[1])/np.where(U[:,1]==0,1,U[:,1])
        t0=np.where(t0>0,t0,0.0); O2=o[None,:]+U*t0[:,None]; L2=Ln-t0
        k0=np.floor((O2-C0)/RES).astype(int); k1=np.floor((E-C0)/RES).astype(int); step=np.sign(U).astype(int)
        with np.errstate(divide='ignore',invalid='ignore'):
            border=C0+(k0+0.5+0.5*step)*RES; tm=np.where(step!=0,(border-O2)/np.where(U==0,1,U),np.inf); td=np.where(step!=0,RES/np.abs(np.where(U==0,1,U)),np.inf)
        cur=k0.copy(); alive=((k0!=k1).any(axis=1))&(L2>0)
        c=k0; ok=(c[:,0]>=0)&(c[:,0]<NX)&(c[:,2]>=0)&(c[:,2]<NZ)&(c[:,1]==IY); cc=c[ok]; seen[cc[:,2]*NX+cc[:,0]]=True
        for it in range(400):
            if not alive.any(): break
            idx=np.nonzero(alive)[0]; dim=np.argmin(tm[idx],axis=1)
            cur[idx,dim]=cur[idx,dim]+step[idx,dim]; tm[idx,dim]=tm[idx,dim]+td[idx,dim]
            c=cur[idx]; ok=((c[:,0]>=0)&(c[:,0]<NX)&(c[:,2]>=0)&(c[:,2]<NZ)&(c[:,1]==IY)&(c!=k1[idx]).all(axis=1)); cc=c[ok]; seen[cc[:,2]*NX+cc[:,0]]=True
            alive[idx]=((cur[idx]!=k1[idx]).any(axis=1))&(tm[idx].min(axis=1)<=L2[idx])
    ek=np.floor((E-C0)/RES).astype(int); inb=((ek>=0)&(ek<np.array([NX,NY,NZ]))).all(axis=1)&(E[:,0]<0.745)&(E[:,0]>-0.745)&(ek[:,1]==IY); ek=ek[inb]
    hu=np.unique(ek[:,2]*NX+ek[:,0]) if len(ek) else np.zeros(0,int)
    hit=np.zeros(NZ*NX,bool); hit[hu]=True
    seen2=seen.reshape(NZ,NX); hit2=hit.reshape(NZ,NX)
    hitf+=hit2; crossf+=seen2
    miss=seen2&~hit2
    run=np.where(hit2,0,np.where(miss,run+1,run)); maxrun=np.maximum(maxrun,run)
    L+=np.where(miss,MISS,0.0); L[np.nonzero(hit2)]+=HIT
    np.clip(L,LMIN,LMAX,out=L)
    trace[0,fi]=L[hz,hx]; trace[1,fi]=L[oz,ox]
pred=np.where(L==0,0,np.where(L>0,2,1))
agree=int((reg&(pred==m)).sum())
print('%s: layer 97 cells %d | model==map %d (%.1f%%) | hole example (x,z idx)=(%d,%d) map state %d, hit %d cross %d maxrun %d | occupied example (%d,%d) hit %d cross %d maxrun %d' % (
    tag, int(reg.sum()), agree, 100*agree/reg.sum(), hx,hz,m[hz,hx],hitf[hz,hx],crossf[hz,hx],maxrun[hz,hx], ox,oz,hitf[oz,ox],crossf[oz,ox],maxrun[oz,ox]))
q=lambda a,p: float(np.percentile(a,p))
for st,lab in ((2,'occupied'),(1,'hole')):
    r=reg&(m==st)
    print('   %-8s n=%4d | hit frames p10/50/90 %.0f/%.0f/%.0f | crossed frames p10/50/90 %.0f/%.0f/%.0f | longest crossed-without-hit run p10/50/90 %.0f/%.0f/%.0f | never hit %d' % (
        lab, r.sum(), q(hitf[r],10),q(hitf[r],50),q(hitf[r],90), q(crossf[r],10),q(crossf[r],50),q(crossf[r],90), q(maxrun[r],10),q(maxrun[r],50),q(maxrun[r],90), int((r&(hitf==0)).sum())))
np.savez('/tmp/box4/trace_%s.npz' % tag, L=L, hitf=hitf, crossf=crossf, maxrun=maxrun, trace=trace, stamps=S, hole_cell=np.array([hx,hz]), occ_cell=np.array([ox,oz]), pred=pred, map_state=m)
