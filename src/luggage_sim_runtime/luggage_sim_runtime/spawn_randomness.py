"""Spawner-only random inputs, also frozen by the offline workload generator."""
import math


def sample_yaw(entry,rng,*,mode='',yaw_range=()):
    mode=(mode or entry.get('yaw_mode','discrete')).strip().lower()
    if mode=='continuous':
        bounds=yaw_range if len(yaw_range)==2 else entry.get('yaw_range',[-math.pi,math.pi])
        return rng.uniform(float(bounds[0]),float(bounds[1]))
    return rng.choice(entry.get('allowed_yaws') or [0.])


def sample_xy(rng,jitter):
    return tuple(rng.uniform(-value,value) if value else 0. for value in jitter)
