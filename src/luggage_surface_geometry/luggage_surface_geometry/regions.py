"""Local regression and explicit four-neighbour connectivity on observed cells."""
import cv2
import numpy as np


def local_planarity(x, y, z, valid, cfg, *, cell_m, unit_m=1.):
    """Solve z = ax + by + c over valid square windows, in metres or grid units."""
    def total(field):
        values = np.where(valid, field, 0.).astype('d', copy=False)
        return cv2.boxFilter(values, -1, (cfg.window, cfg.window),
                             normalize=False, borderType=cv2.BORDER_CONSTANT)

    n = total(1.)
    scale = 1 / np.maximum(n, 1)
    sx, sy, sz = total(x), total(y), total(z)
    xx = total(x*x) - sx*sx*scale
    xy = total(x*y) - sx*sy*scale
    yy = total(y*y) - sy*sy*scale
    xz = total(x*z) - sx*sz*scale
    yz = total(y*z) - sy*sz*scale
    zz = total(z*z) - sz*sz*scale
    det = xx*yy - xy*xy
    regular = det > (cell_m / unit_m)**4
    d = np.where(regular, det, 1.)
    a = (yy*xz - xy*yz)/d
    b = (xx*yz - xy*xz)/d
    variance = np.maximum(0., (zz - a*xz - b*yz)*scale)
    return (valid & (n >= cfg.min_neighbours) & regular &
            (a*a+b*b <= np.tan(np.radians(cfg.max_tilt_deg))**2) &
            (variance <= (cfg.max_local_rms_mm*.001 / unit_m)**2))


def connected_patches(z, local, cfg, *, unit_m=1.):
    # Explicit edges allow two neighbouring but vertically separated regions.
    rows, cols = z.shape
    if not rows or not cols:
        return np.zeros(z.shape, dtype=np.int32)
    expanded = np.zeros((2*rows-1, 2*cols-1), 'u1')
    expanded[::2, ::2] = local
    jump = cfg.link_mm*.001 / unit_m
    expanded[1::2, ::2] = local[:-1] & local[1:] & (np.abs(np.diff(z, axis=0)) <= jump)
    expanded[::2, 1::2] = local[:, :-1] & local[:, 1:] & (np.abs(np.diff(z, axis=1)) <= jump)
    _, raw = cv2.connectedComponentsWithAlgorithm(expanded, 4, cv2.CV_32S, cv2.CCL_WU)
    return raw[::2, ::2].copy()


def contours(mask):
    # Contour vertices are measured cell centres. The raster is authoritative for holes.
    if not np.any(mask):
        return []
    paths, tree = cv2.findContours(mask.astype('u1'), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    return [dict(parent=int(node[3]), xy_cells=path[:, 0, :].tolist())
            for path, node in zip(paths, tree[0])]
