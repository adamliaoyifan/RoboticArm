"""J+ sensor fixture. Only this renderer sees the layout and last settled box."""
from hashlib import sha256
import json
import time

import numpy as np


def render(directory, settled=None, size=None):
    # Optical +Z points downwards. Sample at sub-cell pitch throughout the hull.
    seed = 7
    rng = np.random.default_rng(seed)
    supports = [(.52, -.38, .36, .36, .635), (.52, .04, .36, .36, .645)]
    xy = np.arange(-1.22, 1.221, .007)
    dx, dy = np.meshgrid(xy, xy)
    rays = np.column_stack((dx.ravel(), dy.ravel()))
    rays += rng.uniform(-.0001, .0001, rays.shape)
    depth = np.full(len(rays), 4.8)
    objects = list(supports)
    if settled is not None:
        x, y, z = settled
        w, d, h = size
        objects.append((x, y, w, d, z+h/2))
    for x, y, w, d, top in objects:
        surface = rays * ((5.-top) / 4.8)
        hit = (abs(surface[:, 0]-x) < w/2) & (abs(surface[:, 1]-y) < d/2)
        depth[hit] = np.minimum(depth[hit], 5.-top)
    points = np.column_stack((rays[:, 0]*depth/4.8, -rays[:, 1]*depth/4.8, depth)).astype('<f4')
    path = directory / ('first' if settled is None else 'second')
    np.save(path, points)
    path.with_suffix('.json').write_text(json.dumps(dict(
        version=1, seed=seed, optical_origin=[0, 0, 5], objects=objects,
        points_sha256=sha256(points).hexdigest(), frame='optical'), indent=2))
    return points


def scan(f, prior=None):
    if prior is not None:
        size = list(prior['dimensions'])
        if prior['heading'] % 180:
            size[0], size[1] = size[1], size[0]
        points = render(f.observer.directory, prior['settled'], size)
        f.observer.observe(cloud_points=points)
    else:
        f.observer.observe()
    return f.root.map_port.capture(
        scene_revision='scene', request_id='view-' + str(f.observer.stamp),
        expected_epoch=str(f.observer.epoch), expected_revision=f.observer.lease.identity.map_revision,
        deadline=time.monotonic()+30., require_latest=False)
