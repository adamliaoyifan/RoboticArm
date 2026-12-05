"""Preserve a supplied time law; stretch only when sampled limits require it."""
import numpy as np
from scipy.interpolate import PchipInterpolator

def bounded_timed_reference(q,duration,policy,dt=.02):
 q=np.asarray(q,float)
 if q.ndim!=2 or q.shape[1]!=6 or len(q)<2 or not np.isfinite(q).all():raise ValueError('Expected finite Nx6 joint path')
 if not np.isfinite(duration) or duration<0:raise ValueError('Invalid duration')
 curve=PchipInterpolator(np.linspace(0,1,len(q)),q,axis=0)
 count=max(1,int(np.ceil(duration/dt)))
 for _ in range(12):
  path=curve(np.linspace(0,1,count+1))
  if not policy:return path
  v=np.diff(path,axis=0)/dt
  a=np.diff(np.vstack([np.zeros((1,6)),v,np.zeros((1,6))]),axis=0)/dt
  ratio=max(abs(v).max()/np.radians(policy['speed_deg_s']),np.sqrt(abs(a).max()/np.radians(policy['acceleration_deg_s2'])))
  if ratio<=1.000001:return path
  count=int(np.ceil(count*ratio*1.03))
  if count>100000:raise ValueError('Timed trajectory exceeds 2000 seconds')
 raise ValueError('Timed trajectory rate bound did not converge')

def effective_pick_policy(policy,config,phase):
 out=dict(policy)
 baseline=config['baseline']
 velocity=np.asarray(baseline['selected_usable_joint_max_velocity_deg_s'],float)*config['phase_velocity_fractions'][phase]
 if 'executor_max_velocity_deg_s' in config:
  cap=config['executor_max_velocity_deg_s']*min(config['phase_velocity_fractions'][phase],config['executor_limit_fraction'])
  velocity=np.minimum(np.asarray(baseline['selected_usable_joint_max_velocity_deg_s'],float),cap)
 acceleration=np.asarray(baseline['selected_usable_joint_max_acceleration_deg_s2'],float)
 if 'reference_acceleration_cap_deg_s2' in config:acceleration=np.minimum(acceleration,config['reference_acceleration_cap_deg_s2'])
 out['speed_deg_s']=min(out['speed_deg_s'],float(velocity.min()))
 out['acceleration_deg_s2']=min(out['acceleration_deg_s2'],float(acceleration.min()))
 return out
