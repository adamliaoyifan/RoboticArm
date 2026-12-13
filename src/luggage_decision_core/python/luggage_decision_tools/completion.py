"""Time the durable decision publication, including its final JSON construction.

The immutable manifest is the response available to the offline caller. A
separate completion receipt observes publication after fsync; writing that
measurement and later independent audits are instrumentation, not planning.
"""
import json
import math
import resource
import time
from .evidence import atomic_json,sha256


def publish(store,record,t0):
    began=time.monotonic()
    store.finish(record)
    returned=time.monotonic()
    raw=(store.root/'manifest.json').read_bytes()
    receipt=dict(t0=t0,t_return=returned,elapsed_s=returned-t0,
        publication_s=returned-began,response_bytes=len(raw),manifest_sha256=sha256(raw),
        peak_parent_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        peak_child_rss_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,
        timing_scope='input receipt through durable decision manifest; receipt/audit excluded')
    atomic_json(store.root/'completion.json',receipt)
    observation=dict(record['observation']);observation['elapsed_s']=receipt['elapsed_s']
    if receipt['elapsed_s']>10.:observation['status']='NO_CERTIFIED_PLAN_WITHIN_DEADLINE'
    return observation,receipt


def observed_completion(folder,record,observation):
    receipt=json.loads((folder/'completion.json').read_text())
    values=[receipt[key] for key in ('t0','t_return','elapsed_s','publication_s')]
    if not all(type(x) in (int,float) and math.isfinite(x) for x in values):
        raise ValueError('INVALID_COMPLETION_CLOCK')
    raw=(folder/'manifest.json').read_bytes()
    if receipt['manifest_sha256']!=sha256(raw) or receipt['response_bytes']!=len(raw):
        raise ValueError('COMPLETION_MANIFEST_BINDING')
    if receipt['elapsed_s']<0. or receipt['publication_s']<0.:
        raise ValueError('INVALID_COMPLETION_DURATION')
    if receipt['response_bytes']>40*1024*1024:raise ValueError('RESPONSE_BYTE_CAP')
    observation['closure_error_s']=receipt['t_return']-receipt['t0']-receipt['elapsed_s']
    # Do not erase an invalid producer claim merely because the external
    # duration was smaller. Both must respect the same deadline.
    observation['elapsed_s']=max(observation['elapsed_s'],receipt['elapsed_s'])
    return receipt
