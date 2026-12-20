"""Pure source-time local speed cap; never changes the geometric path."""
import math


def stage_window(reference, suffix, start_fraction, end_fraction):
    if not 0 <= start_fraction < end_fraction <= 1:
        raise ValueError('Local speed fractions must satisfy 0 <= start < end <= 1')
    labels=reference.get('source_stages',[])
    times=reference.get('source_times_s',[])
    if len(times)!=len(labels) or len(times)<2:
        raise ValueError('Local slowdown requires source_times_s; regenerate the cycle with current compose_cycle.py')
    if not all(math.isfinite(t) for t in times) or any(b<a for a,b in zip(times,times[1:])):
        raise ValueError('Source stage times must be finite and monotonic')
    spans=[]
    i=0
    while i<len(labels):
        j=i+1
        while j<len(labels) and labels[j]==labels[i]:j+=1
        if labels[i]==suffix or labels[i].endswith('_'+suffix):
            a=times[i];b=times[min(j,len(times)-1)]
            if b>a:spans.append((a+(b-a)*start_fraction,a+(b-a)*end_fraction))
        i=j
    if len(spans)!=1:
        raise ValueError('Expected exactly one nonempty local slowdown stage: '+suffix)
    return spans[0]


def local_scale(source_time_s, base_scale, window, slow_scale, ramp_s):
    if not window:return base_scale
    if not math.isfinite(slow_scale) or not 0<slow_scale<=1 or not math.isfinite(ramp_s) or ramp_s<=0:
        raise ValueError('Local scale must be in (0,1] and ramp seconds positive')
    a,b=window
    distance=max(a-source_time_s,source_time_s-b,0.)
    if distance>=ramp_s:return base_scale
    u=distance/ramp_s
    smooth=u*u*(3-2*u)
    cap=slow_scale+(base_scale-slow_scale)*smooth
    return min(base_scale,cap)


def tail_scale(source_time_s,base_scale,last_source_time_s,fraction,slow_scale,ramp_s=1.):
    """Begin smooth deceleration before the protected tail, never speed up.

fraction=1 disables the tail cap, as used for empty-return streams.
"""
    if fraction>=1:return base_scale
    return local_scale(source_time_s,base_scale,
        (fraction*last_source_time_s,float('inf')),slow_scale,ramp_s)
