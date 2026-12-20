"""Session-local model reuse. Every request still replaces scene state.

Keys cover URDF contents, scene calibration, catalogs, options and waypoints.
Unused nominal arrival slots are hidden actors, never placement lookahead.
"""
import hashlib
import json
from pathlib import Path
import time


def runtime_catalog(profile, prefix, current, *, padding=0.):
    catalog = [list(v) for v in prefix]+[list(current)]
    nominal = profile['packing'].get('nominal_arrivals_m', [])
    if profile.get('task_mode') == 'stacked14' and nominal:
        catalog += [[d[0]+2*padding,d[1]+2*padding,d[2]]
                    for d in nominal[len(catalog):]]
    return catalog


def model_key(catalog, site_urdf, options, waypoints):
    options = dict(options)
    options.pop('site_urdf', None)
    import compare
    value = dict(catalog=catalog, robot=Path(site_urdf).read_text(),
                 calibration=Path(compare.SCENE).read_text(),
                 options=options, waypoints=waypoints)
    return hashlib.sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()


class RuntimePool:
    def __init__(self):
        self.pick_entry = None
        self.place_key = None
        self.pick_builds = 0
        self.place_builds = 0

    def pick(self, out, catalog, site_urdf, options, waypoints):
        from suitcase_capture import make_runtime
        from observed_collision import Collision
        began = time.monotonic()
        key = model_key(catalog,site_urdf,options,waypoints)
        reused = self.pick_entry is not None and self.pick_entry['key'] == key
        if not reused:
            r = make_runtime(out,catalog,site_urdf=site_urdf,
                             static_boxes=options.get('static_boxes',[]))
            r.collision = Collision(r.w)
            self.pick_entry = dict(key=key,runtime=r,frame=r.frame,execute=r.execute,
                                   filters=set(r.collision.filters))
            self.pick_builds += 1
        item = self.pick_entry
        r = item['runtime']
        # The recorder overrides these callbacks on each request. Restore native
        # callbacks before seeding a new scene; never call the previous recorder.
        r.frame = item['frame'];r.execute = item['execute']
        r.w.held = None
        r.collision.filters = set(item['filters'])
        r.collision.last_hits = []
        r.events.clear()
        return r,dict(reused=reused,model_builds=self.pick_builds,
                      checkout_s=time.monotonic()-began,key=key)

    def place(self, out, catalog, site_urdf, options, waypoints):
        from straight_place import async_sparse_place as worker
        began = time.monotonic()
        key = model_key(catalog,site_urdf,options,waypoints)
        reused = self.place_key == key and worker._WORKER is not None
        if not reused:
            worker.release_worker()
            worker.initialize_worker(out,catalog,waypoints,options)
            self.place_key = key
            self.place_builds += 1
        else:
            # The per-round URDF path can change while its content stays equal.
            r = worker._WORKER['runtime']
            r.planner_options = dict(options)
            r.planner_options['empty_observation_q_rad'] = list(waypoints['observation']['q_rad'])
        return dict(reused=reused,model_builds=self.place_builds,
                    checkout_s=time.monotonic()-began,key=key)
