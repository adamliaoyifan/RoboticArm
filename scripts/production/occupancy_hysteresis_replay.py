"""Fixed-input native occupancy ablation helpers (no online authority)."""
import ctypes
import gzip
import hashlib
import importlib.util
import json
import struct
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation'
MODELS = {'M0': .5, 'H1': .3, 'H2': .25, 'H3': .2}


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + '\n')


class Native:
    def __init__(self, geometry_values, resolution, threshold, odds=None, sources=None):
        self.lib = ctypes.CDLL('/tmp/elfin_occ_hysteresis_replay.so')
        ptr = ctypes.c_void_p
        self.lib.hys_new.argtypes = [ptr, ctypes.c_double, ctypes.c_double, ptr, ptr]
        self.lib.hys_new.restype = ptr
        self.lib.hys_step.argtypes = [ptr, ptr, ptr, ptr, ctypes.c_int, ptr]
        self.lib.hys_copy.argtypes = [ptr, ptr, ptr, ptr]
        self.lib.hys_delete.argtypes = [ptr]
        self.lib.hys_error.restype = ctypes.c_char_p
        values = np.array(geometry_values, dtype='float64')
        self.shape = (int(np.ceil((values[3]-values[2])/resolution)),
                      int(np.ceil(values[1]/resolution)), int(np.ceil(values[0]/resolution)))
        if odds is not None:
            odds = np.ascontiguousarray(odds, dtype='float32')
            sources = np.ascontiguousarray(sources, dtype='uint8')
        self.handle = self.lib.hys_new(values.ctypes.data, resolution, threshold,
            None if odds is None else odds.ctypes.data, None if sources is None else sources.ctypes.data)
        if not self.handle:
            raise RuntimeError(self.lib.hys_error())
        self.states = np.zeros(self.shape, dtype='uint8')
        self.odds = np.zeros(self.shape, dtype='float32')
        self.sources = np.zeros(self.shape, dtype='uint8')
        self.copy()

    def copy(self):
        self.lib.hys_copy(self.handle, self.states.ctypes.data, self.odds.ctypes.data, self.sources.ctypes.data)

    def step(self, origin, points, labels):
        origin = np.ascontiguousarray(origin, dtype='float64')
        points = np.ascontiguousarray(points, dtype='float64')
        labels = np.ascontiguousarray(labels, dtype='uint8')
        counters = np.zeros(3, dtype='int64')
        if self.lib.hys_step(self.handle, origin.ctypes.data, points.ctypes.data,
                             labels.ctypes.data, len(points), counters.ctypes.data):
            raise RuntimeError(self.lib.hys_error())
        self.copy()
        return counters.tolist()

    def close(self):
        self.lib.hys_delete(self.handle)
        self.handle = None

    def digest(self):
        return hashlib.sha256(self.states.tobytes()+self.odds.tobytes()+self.sources.tobytes()).hexdigest()


def cloud_arrays(cloud, transform):
    fields = {f.name: f.offset for f in cloud.fields}
    dtype = np.dtype(dict(names=['x','y','z'], formats=['<f4']*3,
                         offsets=[fields[a] for a in 'xyz'], itemsize=cloud.point_step))
    raw = np.ndarray((cloud.height,cloud.width), dtype=dtype, buffer=cloud.data,
                     strides=(cloud.row_step,cloud.point_step)).reshape(-1)
    xyz = np.column_stack([raw[a] for a in 'xyz']).astype('float64')
    labels = np.zeros(len(xyz), dtype='uint8')
    if 'structure_terminal' in fields:
        labels = np.ndarray((cloud.height,cloud.width), dtype='uint8', buffer=cloud.data,
                offset=fields['structure_terminal'], strides=(cloud.row_step,cloud.point_step)).reshape(-1).copy()
    valid = np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)
    t,q = transform.transform.translation,transform.transform.rotation
    origin = np.array([t.x,t.y,t.z])
    rotation = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    endpoints = xyz[valid] @ rotation.T + origin
    labels = labels[valid]
    labels[endpoints[:, 2] >= 2.0] = 1
    return origin, endpoints, labels


def run03():
    source = ROOT/'docs/status/evidence/run03_top_erosion/20261209'
    scoring = module('old_scoring', ROOT/'docs/status/evidence/lidar_dual_gating/20261209/build_evidence.py')
    with (source/'grid10536.bin').open('rb') as f:
        n, = struct.unpack('<I',f.read(4))
        odds = np.frombuffer(f.read(n*4),dtype='<f4').copy()
        sources = np.frombuffer(f.read(n),dtype='uint8').copy()
    frames=[]
    with (source/'frames.bin').open('rb') as f:
        count, = struct.unpack('<I',f.read(4))
        for _ in range(count):
            stamp,observed,revision,n = struct.unpack('<QQQI',f.read(28))
            tq=np.frombuffer(f.read(56),dtype='<f8')
            points=np.frombuffer(f.read(n*24),dtype='<f8').reshape(n,3)
            labels=np.frombuffer(f.read(n),dtype='uint8')
            frames.append((tq[:3],points@Rotation.from_quat(tq[3:]).as_matrix().T+tq[:3],labels,revision))
    rows={}
    for name,threshold in MODELS.items():
        repetitions=[]
        for repeat in range(2):
            native=Native([1.49,1.97,.53,2.01,1,.55,.985,.9],.02,threshold,odds,sources)
            flips=0
            for origin,points,labels,revision in frames:
                flips+=native.step(origin,points,labels)[2]
            occupied=(native.states==2)&(native.sources!=3)&(native.sources!=5)
            tops=np.max(np.where(occupied,np.arange(native.shape[0])[:,None,None],-1),axis=0).ravel()
            foot,match,_=scoring.footprint_maps(tops)
            repetitions.append(native.digest())
            if repeat==0:
                np.savez_compressed(OUT/f'run03_{name}.npz',states=native.states,odds=native.odds,sources=native.sources)
            native.close()
        rows[name]=dict(threshold=threshold,frames=len(frames),matched_columns=int(match.sum()),
                        expected_columns=int(foot.sum()),flips=flips,normalized_sha256=repetitions,
                        repeat_equal=repetitions[0]==repetitions[1])
        print(name,rows[name],flush=True)
    write_json(OUT/'run03.json',rows)


if __name__=='__main__':
    run03()
