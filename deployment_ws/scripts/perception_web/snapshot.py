"""One on-demand OCC read, sharing the lease between surface and voxel pages."""
import math
import numpy as np
from uld_occ_observer.srv import GetSnapshot, ReadCells, ReadSurface, ReleaseSnapshot
from views import heat, pack


def read_map(call, geometry, resolution):
    lease = call(GetSnapshot, 'get_snapshot', max_age_ms=2000, allow_stale=True)
    try:
        if lease.validity.state != 'VALID':
            raise ValueError('快照已失效')
        if lease.identity.geometry_hash != geometry.geometry_hash:
            raise ValueError('ULD 几何摘要不一致')

        def pages(service, name, **kwargs):
            cursor = 0
            while True:
                page = call(service, name, handle=lease.handle, cursor=cursor,
                            limit=65536, **kwargs)
                if (page.validity.state != 'VALID' or
                        page.validity.generation != lease.validity.generation or
                        page.identity != lease.identity):
                    raise ValueError('快照已失效')
                yield page
                if page.done:
                    return
                if page.next_cursor <= cursor:
                    raise ValueError('分页游标未推进')
                cursor = page.next_cursor

        nx, ny, nz = [math.ceil(d / resolution) for d in
                      (geometry.length, geometry.width, geometry.height)]
        surface = np.full((ny, nx), np.nan)
        total = 0
        for page in pages(ReadSurface, 'read_surface'):
            total += len(page.x)
            valid = np.asarray(page.has_occupied, dtype=bool)
            surface[np.asarray(page.y)[valid], np.asarray(page.x)[valid]] = (
                np.asarray(page.top_z)[valid] - geometry.floor_z)
        if total != nx*ny:
            raise ValueError('请核对 observer 栅格分辨率')
        image = heat(surface[::-1], geometry.height, np.isfinite(surface[::-1]))
        occupied = []
        count = 0
        for page in pages(ReadCells, 'read_cells', end=[nx, ny, nz]):
            indices = np.flatnonzero(np.asarray(page.states) == 2) + count
            occupied.append(indices)
            count += len(page.states)
        if count != nx*ny*nz:
            raise ValueError('体素分页不完整')
        flat = np.concatenate(occupied)
        z, y, x = np.unravel_index(flat, (nz, ny, nx))
        points = (np.column_stack((x, y, z)) + .5)*resolution
        points += [-geometry.half_x, -geometry.half_y, geometry.floor_z]
        # Display only. The observer and planning clients retain their own age limits.
        age = f'采集滞后 {lease.age_ns / 1e9:.1f} s'
        if lease.stale:
            age = '过期 · 仅预览 · ' + age
        return image, pack(points), f'R{lease.identity.map_revision} · {len(points)} 占据 · {age}'
    finally:
        call(ReleaseSnapshot, 'release_snapshot', handle=lease.handle)
