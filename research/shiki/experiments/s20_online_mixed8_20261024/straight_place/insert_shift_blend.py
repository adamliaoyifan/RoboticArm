"""Small, fully revalidated joint-Hermite splice at an insert/shift corner."""
import numpy as np


def blend_corner(a,b,tcp,validate,policy,check_joint,radius=.003,dt=.02):
    a=np.asarray(a);b=np.asarray(b)
    if len(a)<5 or len(b)<5:return None,dict(reason='short segment')
    corner=tcp(a[-1])[:3]
    i=len(a)-3
    while i>1 and np.linalg.norm(tcp(a[i-1])[:3]-corner)<=radius:i-=1
    j=1
    while j<len(b)-3 and np.linalg.norm(tcp(b[j+1])[:3]-corner)<=radius:j+=1
    if np.linalg.norm(tcp(a[i])[:3]-corner)>radius or np.linalg.norm(tcp(b[j])[:3]-corner)>radius:
        return None,dict(reason='no local corner window')
    old_steps=len(a)-1-i+j+1
    q0,q1=a[i],b[j]
    v0=(a[i+1]-a[i-1])/(2*dt);v1=(b[j+1]-b[j-1])/(2*dt)
    acc0=(a[i+1]-2*a[i]+a[i-1])/dt**2
    acc1=(b[j+1]-2*b[j]+b[j-1])/dt**2
    start=tcp(a[0])[:3];finish=tcp(b[-1])[:3]
    def line_distance(p,x,y):
        delta=y-x
        t=np.clip((p-x)@delta/max(delta@delta,1e-14),0.,1.)
        return np.linalg.norm(p-x-t*delta)
    trials=sorted(set(np.linspace(max(4,int(old_steps*.15)),max(4,old_steps-1),20).astype(int)))
    for steps in trials:
        if steps>=old_steps:continue
        duration=steps*dt;c0=q0;c1=v0*duration;c2=acc0*duration**2/2
        rhs=np.vstack([q1-c0-c1-c2,v1*duration-c1-2*c2,acc1*duration**2-2*c2])
        c3,c4,c5=np.linalg.solve([[1,1,1],[3,4,5],[6,12,20]],rhs)
        u=np.linspace(0,1,steps+1)[:,None]
        bridge=c0+c1*u+c2*u**2+c3*u**3+c4*u**4+c5*u**5
        joined=np.vstack([a[:i+1],bridge[1:],b[j+1:]])
        velocity=np.diff(joined,axis=0)/dt
        acceleration=np.diff(velocity,axis=0)/dt
        if np.max(abs(velocity))>np.radians(policy['speed_deg_s']) or np.max(abs(acceleration))>np.radians(policy['acceleration_deg_s2']):continue
        try:check_joint(joined)
        except ValueError:continue
        error=0.;ok=True
        for q in bridge:
            pose=tcp(q);p=pose[:3]
            distance=min(line_distance(p,start,corner),line_distance(p,corner,finish))
            error=max(error,float(distance))
            if distance>.005 or np.linalg.norm(p-corner)>2*radius or not validate(q,pose):ok=False;break
        if ok:
            return (a[:i+1],bridge[1:],b[j+1:]),dict(success=True,radius_m=radius,
                max_line_deviation_m=error,old_corner_s=old_steps*dt,new_corner_s=duration,
                saved_reference_s=(old_steps-steps)*dt,
                max_speed_deg_s=float(np.degrees(abs(velocity).max())),
                max_acceleration_deg_s2=float(np.degrees(abs(acceleration).max())))
    return None,dict(success=False,reason='no shorter splice satisfies geometry, CAD and joint constraints')
