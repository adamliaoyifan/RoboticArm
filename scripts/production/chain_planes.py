"""Independent checks of the LiDAR OCC snapshot and policy's horizontal support patches."""
from collections import defaultdict
import gzip
from hashlib import sha256
import json
import math


def components(rows):
    """4-connected equal-height cells in the OCC frame, with unknowns excluded."""
    cells = {}
    for x, y, z in rows:
        if not math.isfinite(z) or (x, y) in cells:
            raise ValueError('invalid observed column')
        cells[x, y] = z
    while cells:
        seed, level = cells.popitem()
        pending = [seed]
        members = []
        while pending:
            x, y = pending.pop()
            members.append((x, y))
            for neighbor in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if cells.get(neighbor) == level:
                    del cells[neighbor]
                    pending.append(neighbor)
        yield level, members


def region_summary(rows, geometry):
    """Compare the largest observed regions to actual policy input in container_link."""
    from shapely.geometry import box
    from shapely import intersects_xy
    from shapely.ops import unary_union

    x0, y0 = geometry['surface_origin_xy']
    pitch = geometry['surface_pitch_m']

    def extent(patch):
        return box(*patch['lower'][:2], *patch['upper'][:2])

    prior = unary_union([extent(p) for p in geometry['placed']])
    groups = sorted(components(rows), key=lambda pair: (len(pair[1]), pair[0]), reverse=True)
    result = []
    for z, cells in groups[:5]:
        # A connected occupied region need not be available for bearing weight.
        patches = unary_union([extent(p) for p in geometry['supports']
                               if not p.get('non_bearing') and abs(p['z_container'] - z) <= 1e-9])
        x, y = zip(*((x0 + (i+.5)*pitch, y0 + (j+.5)*pitch) for i,j in cells))
        result.append(dict(columns=len(cells), z_m=z,
                           over_prior_footprint=int(intersects_xy(prior, x, y).sum()),
                           in_policy_support=int(intersects_xy(patches, x, y).sum())))
    return dict(connected_regions=len(groups), largest_occupied_regions=result)


def support(geometry, placement, source):
    from shapely.geometry import box
    from shapely.ops import unary_union

    lower = placement['lower']
    footprint = box(*lower[:2], *placement['upper'][:2])
    levels = defaultdict(list)
    contact = []
    for patch in geometry['supports']:
        if not patch['observed'] or patch['authority'] != source or not source:
            raise ValueError('unbound support')
        if patch.get('non_bearing'):
            continue
        z = patch['z_container']
        rectangle = box(*patch['lower'][:2], *patch['upper'][:2])
        levels[z].append(rectangle)
        if abs(lower[2]-z) <= 1e-9:
            clipped = footprint.intersection(rectangle)
            if clipped.area > 0:
                contact.append(clipped)
    area = unary_union(contact).area
    if (not contact or not footprint.area or geometry['identity'] != source
            or placement['support_authority'] != (source+';') * len(contact)
            or abs(area / footprint.area - placement['support_ratio']) > 1e-9
            or area / footprint.area < geometry['min_support_ratio'] - 1e-9):
        raise ValueError('support coverage mismatch')
    return dict(support_plane_z_m=lower[2], contact_area_m2=area, footprint_m2=footprint.area,
                support_patches=len(contact), prior_boxes=len(geometry['placed']),
                directed_patches=sum('measured_direction' in p for p in geometry['supports']),
                blocking_regions=len(geometry['blocked']),
                support_levels=[dict(z_m=z, patches=len(p), area_m2=unary_union(p).area)
                                for z,p in sorted(levels.items())])


def snapshot(world, source, geometry):
    from rclpy.serialization import deserialize_message
    from uld_occ_observer.srv import ReadSurface
    root = world / 'operation/prepare'
    cursor, known, unknown, cells, complete = 0, 0, 0, [], False
    if source['producer'] != 'observer' or source['last_integrated_stamp_ns'] <= 0:
        raise ValueError('missing live OCC source')
    with (root/'boundaries.jsonl').open() as stream:
        for row in map(json.loads, stream):
            if row['boundary'] != 'observer_read_surface_response':
                continue
            data = gzip.decompress((root/row['file']).read_bytes())
            if sha256(data).hexdigest() != row['sha256']:
                raise ValueError('surface hash mismatch')
            page = deserialize_message(data, ReadSurface.Response)
            if page.identity.map_revision != source['map_revision']:
                continue
            if (complete or page.status != 'OK' or page.validity.state != 'VALID'
                    or page.validity.generation != source['validity_generation']
                    or str(page.identity.epoch) != str(source['epoch'])
                    or any(getattr(page.identity, k) != source[k] for k in
                           ('geometry_hash','observed_revision','last_integrated_stamp_ns','config_digest'))
                    or page.next_cursor != cursor+len(page.x)):
                raise ValueError('map page binding')
            for x,y,count,active,total,occupied,z in zip(page.x, page.y, page.sensor_known_count,
                                             page.active_count, page.known_count,
                                             page.has_occupied, page.top_z, strict=True):
                if not count <= total <= active:
                    raise ValueError('invalid OCC counts')
                unknown += active - total
                known += count
                if occupied and count:
                    cells.append((x,y,z))
            complete, cursor = page.done, page.next_cursor
    if not complete or not known:
        raise ValueError('incomplete OCC surface')
    return dict(columns=cursor, known_voxels=known, unknown_voxels=unknown, occupied_columns=len(cells),
                **region_summary(cells, geometry),
                integrated_ns=source['last_integrated_stamp_ns'], digest=source['content_sha256'])
