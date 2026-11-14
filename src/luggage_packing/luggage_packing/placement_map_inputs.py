"""Map-read boundary for placement; transport remains owned by shared O/G ports.

The solver uses floor-relative heights and the owner's native XY origin. Volume
coordinates remain container-absolute. This module never resamples or fills cells.
"""
import math
import threading
import time


class SnapshotServiceCaller:
    """One operation deadline, with a per-RPC cap and late acquisition cleanup."""

    def __init__(self, service_timeout_s):
        self.service_timeout_s = float(service_timeout_s)
        if not math.isfinite(self.service_timeout_s) or self.service_timeout_s <= 0:
            raise ValueError('POSITIVE_MAP_SERVICE_TIMEOUT_REQUIRED')

    def __call__(self, client, request, deadline, stage, *, late_response=None):
        limit = min(deadline, time.monotonic()+self.service_timeout_s)
        if not client.wait_for_service(timeout_sec=max(0., limit-time.monotonic())):
            raise TimeoutError('%s service missing: %s' % (stage, client.srv_name))
        future = client.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _: completed.set())
        if not completed.wait(max(0., limit-time.monotonic())):
            if late_response is not None:
                def release_late(result):
                    if result.exception() is None and result.result() is not None:
                        late_response(result.result())
                future.add_done_callback(release_late)
            raise TimeoutError('%s deadline' % stage)
        response = future.result()
        if response is None:
            raise RuntimeError('%s returned no response' % stage)
        return response


def solver_surface_from_record(record, *, inner_size, hull_descriptor):
    """Convert only the height datum; retain explicit native origin and revision."""
    floor = float(record['floor_z_container'])
    resolution = float(record['resolution_m'])
    origin = tuple(float(v) for v in record['origin_xy_container'])
    if (len(origin) != 2 or not all(math.isfinite(v) for v in (*origin, floor, resolution))
            or resolution <= 0):
        raise ValueError('INVALID_NATIVE_SURFACE_GRID')
    inner_l, inner_w, inner_h = inner_size
    heights, states, confidence = [], [], []
    inverse = dict(sensor='sensor', verified_geometry='geometry', initial_empty='initial_empty')
    for row_z, row_s, row_c in zip(record['surface_z_container'], record['state'], record['confidence']):
        heights.append([float(z)-floor if z is not None else 0. for z in row_z])
        states.append(list(row_s))
        confidence.append([inverse.get(c, 'none') for c in row_c])
    return dict(geometry_hash=str(record['geometry_hash']), geometry_descriptor=dict(hull_descriptor),
        resolution=resolution, nx=len(heights), ny=len(heights[0]) if heights else 0,
        origin_local=list(origin), inner_size=[inner_l, inner_w, inner_h], floor_z=0.,
        center_base=[0., 0., floor+inner_h/2], yaw=0., map_revision=int(record['map_revision']),
        height=heights, state=states, confidence=confidence)
