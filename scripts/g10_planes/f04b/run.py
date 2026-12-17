"""Installed-package checkpoint workload with no reference inputs."""
import json
from pathlib import Path
import resource
import sys
from time import monotonic

import numpy as np
from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_msgs.msg import DetectionFrame
from luggage_packing.clearance_report import clearance_report
from luggage_packing.height_envelope import build_height_envelope
from luggage_packing.horizontal_contact_support import HorizontalContactSupport
from luggage_planning.placement_prior.volume import _close_conservative_z_slits
from rclpy.serialization import deserialize_message
from snapshot import restore

start = monotonic()
raw, surface = restore(Path('/input'), '/restore')
vol = raw.volume
shape = vol.dimensions_xyz[::-1]
active = np.asarray(vol.active).reshape(shape)
states = np.frombuffer(vol.states, 'u1').reshape(shape)
closed = _close_conservative_z_slits(active & (states != 1), active, 4)
hypotheses = [estimate_plane(surface, vol, i) for i in (1, 3)]
heights = surface.surface_z_container-.53
native = HorizontalContactSupport(dict(height=heights.T, state=surface.state.T, resolution=.01,
    nx=149, ny=197, origin_local=surface.origin_xy_m))
windows = []
baseline = {}
for name, ids in [('A', [(12,58,0), (12,57,0), (9,11,1)]),
                  ('B', [(10,8,1), (16,59,0), (10,1,1)])]:
    box = deserialize_message(Path('/input/'+name).read_bytes(), DetectionFrame).box
    env = build_height_envelope(source=str(raw.source), active=active, states=states, closed=closed,
        resolution_m=.01, origin_xyz=vol.origin_container, ceiling_z=2.117, box_height_m=box.height)
    for x, y, flip in ids:
        key = f'{name}_c{x:03}_{y:03}_f{flip}_h0'
        size = np.array([box.width, box.depth])[::-1 if flip else 1]
        center = surface.origin_xy_m + .01*(np.array([x,y])+np.ceil(size*100)/2)
        bounds = np.array([(*center-size/2,1.30), (*center+size/2,1.30+box.height)])
        baseline[key] = native.evaluate(center, size, .77, .6)
        clearance_report(env, bounds, source=str(raw.source))
        windows.append((key, env, bounds))
common = monotonic()-start
Path('native.json').write_text(json.dumps(baseline))
samples = {}
count = int(sys.argv[1])
if count:
    from luggage_packing.support_report import SupportReporter
    reports = {}
    for key, env, bounds in windows:
        reporter = SupportReporter(surface, vol, hypotheses, env)
        samples[key] = []
        for _ in range(count):
            before = monotonic()
            report = reporter.report(bounds)
            samples[key].append(1000*(monotonic()-before))
        off = reporter.report(bounds, infer=False)
        assert off['native'] == report['native'] and off['clearance'] == report['clearance']
        assert all(p['estimated'] == p['measured'] for p in off['planes'].values())
        reports[key] = dict(bounds=bounds, **report)
    np.savez('support.npz', z=heights, **{str(p.plane_id):p.band_mask | p.mask4 for p in hypotheses})
    Path('support.json').write_text(json.dumps(reports, default=lambda a:a.tolist(), allow_nan=False))
Path('metrics.json').write_text(json.dumps(dict(common_s=common, total_s=monotonic()-start,
    samples_ms=samples, rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)))
