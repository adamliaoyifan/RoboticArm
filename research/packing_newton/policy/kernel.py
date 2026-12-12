"""Warp port of the nominal, no-registered-cargo KnownFreeVolume predicate."""
import warp as wp


@wp.kernel
def query(states: wp.array4d(dtype=wp.uint8),
          active: wp.array4d(dtype=wp.uint8),
          bounds: wp.array3d(dtype=wp.int32),
          rows: wp.array(dtype=wp.int32),
          result: wp.array2d(dtype=wp.int32)):
    row, slot = wp.tid()
    world = rows[row]
    x0, y0, z0 = bounds[world, slot, 0], bounds[world, slot, 1], bounds[world, slot, 2]
    x1, y1, z1 = bounds[world, slot, 3], bounds[world, slot, 4], bounds[world, slot, 5]
    if (x0 < 0 or y0 < 0 or z0 < 0 or x1 > states.shape[3] or y1 > states.shape[2]
            or z1 > states.shape[1] or x0 >= x1 or y0 >= y1 or z0 >= z1):
        result[row, slot] = 3
        return
    code = int(0)
    for z in range(z0, z1):
        for y in range(y0, y1):
            for x in range(x0, x1):
                value = int(states[world, z, y, x])
                if int(active[world, z, y, x]) == 0 or (value != 1 and value != 2):
                    result[row, slot] = 1
                    return
                if value == 2:
                    code = 2
    result[row, slot] = code
