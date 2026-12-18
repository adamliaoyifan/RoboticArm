"""P3 local elevation estimates. Millimetres above the inner floor, indexed [y,x]."""
from dataclasses import dataclass
import numpy as np

SHAPE = (70, 65)
GRID = 0.01
ORIGIN = np.array([-.745, -.985])
FLOOR = .530
P3_BAND = (660, 860)
MAX_GAP = 10.0
SYSTEMATIC = 3.0
MIN_SCATTER = 5.0
MAX_BLOCKS = 4
MIN_FRAMES = 3
MIN_BLOCKS = 2
BLOCK_NS = 1_000_000_000


@dataclass(frozen=True)
class Frames:
    cell: np.ndarray
    stamp: np.ndarray
    height: np.ndarray

    def select(self, mask):
        return Frames(self.cell[mask], self.stamp[mask], self.height[mask])


def grouped_median(keys, values):
    order = np.lexsort((values, keys))
    labels, start, n = np.unique(keys[order], return_index=True, return_counts=True)
    v = values[order]
    return labels, (v[start + (n-1)//2] + v[start + n//2]) / 2


def reduce_sensor(observations):
    """One vote per frame and column. Group frames before estimating precision."""
    cell, stamp, z = observations.cell, observations.stamp, observations.height
    if (cell.ndim != 1 or cell.shape != stamp.shape or cell.shape != z.shape
            or cell.dtype.kind not in 'iu' or stamp.dtype.kind not in 'iu'
            or not np.isfinite(z).all() or np.any((cell < 0) | (cell >= np.prod(SHAPE)))):
        raise ValueError('invalid sensor observations')
    out = {k: np.zeros(SHAPE, dtype=np.int32) for k in ('frames','blocks','high_frames')}
    out['mu'] = np.full(SHAPE, np.nan)
    out['variance'] = np.full(SHAPE, np.nan)
    out['conflict'] = np.zeros(SHAPE, bool)
    order = np.lexsort((stamp,cell))
    ids, start, size = np.unique(cell[order], return_index=True, return_counts=True)
    for key, first, count in zip(ids, start, size):
        ix = order[first:first+count]
        t, h = stamp[ix], z[ix]
        if np.any(t[1:] == t[:-1]):
            raise ValueError('duplicate frame in column')
        upper = (h > P3_BAND[1]) & (h < 980)
        out['high_frames'].flat[key] = upper.sum()
        out['conflict'].flat[key] = upper.sum() >= MIN_FRAMES
        mask = (h >= P3_BAND[0]) & (h <= P3_BAND[1])
        h = h[mask]
        groups = t[mask] // BLOCK_NS
        out['frames'].flat[key] = len(h)
        blocks, med = grouped_median(groups, h)
        out['blocks'].flat[key] = len(blocks)
        if len(h) < MIN_FRAMES or len(blocks) < MIN_BLOCKS:
            continue
        centre = np.median(med)
        keep = abs(h-centre) <= MAX_GAP
        if (~keep).sum() >= MIN_FRAMES or keep.sum() < MIN_FRAMES:
            out['conflict'].flat[key] = True
            continue
        _, accepted = grouped_median(groups[keep], h[keep])
        if len(accepted) < MIN_BLOCKS:
            continue
        scatter = max(MIN_SCATTER, np.std(h[keep], ddof=1))
        out['mu'].flat[key] = np.mean(accepted)
        out['variance'].flat[key] = scatter**2 / min(MAX_BLOCKS,len(accepted))
    return out


def fuse(lidar, depth, near, *, include_near=False):
    """Independent random terms combine by precision. Shared bias stays outside."""
    l, d = lidar['mu'], depth['mu']
    use_near = include_near & ~np.isfinite(d) & np.isfinite(near['mu'])
    d = np.where(use_near, near['mu'], d)
    camera_var = np.where(use_near, near['variance'] + 10.0**2, depth['variance'])
    both = np.isfinite(l) & np.isfinite(d)
    mismatch = both & (abs(l-d) > MAX_GAP)
    near_disagrees = ((abs(l-near['mu']) > MAX_GAP) | (abs(d-near['mu']) > MAX_GAP))
    conflict = lidar['conflict'] | depth['conflict'] | near['conflict'] | mismatch | near_disagrees
    available = np.isfinite(l) | np.isfinite(d)
    valid = available & ~conflict
    wl = np.nan_to_num(1/lidar['variance'])
    wd = np.nan_to_num(1/camera_var)
    mu = np.full(SHAPE, np.nan)
    var = np.full(SHAPE, np.nan)
    weight = wl+wd
    mu[valid] = ((wl*np.nan_to_num(l)+wd*np.nan_to_num(d))[valid] / weight[valid])
    var[valid] = 1/weight[valid] + SYSTEMATIC**2
    sigma = np.sqrt(var)
    out = dict(mu_mm=mu, variance_mm2=var, sigma_mm=sigma, low_mm=mu-1.96*sigma,
               high_mm=mu+1.96*sigma, valid=valid, conflict=conflict, mismatch=mismatch,
               near_disagrees=near_disagrees, use_near=use_near & valid, origin_xy_m=ORIGIN, resolution_m=GRID,
               floor_z_m=FLOOR, sensor_bits=((np.isfinite(l) & valid).astype('u1')+2*(np.isfinite(d) & valid)).astype('u1'))
    for name, sensor in [('lidar',lidar),('depth',depth),('near',near)]:
        out.update({name+'_'+k:v for k,v in sensor.items()})
    return out


def compare_occ(result, grid):
    if grid.shape != (159,197,149) or not np.isin(grid, [0,1,2,3]).all():
        raise ValueError('invalid occupancy grid')
    mu = result['mu_mm']
    y,x = np.indices(SHAPE)
    layer = np.ceil(np.nan_to_num(mu)/10-1e-9).astype(int)-1
    at = grid[np.maximum(layer,0),y,x]
    top = np.where(grid[:98,:SHAPE[0],:SHAPE[1]]==2, np.arange(98)[:,None,None]*10, -1).max(0)
    return dict(occ_free=result['valid'] & (at==1), occ_above=result['valid'] & (top>=mu+10),
                occ_at=np.where(result['valid'],at,255).astype('u1'))
