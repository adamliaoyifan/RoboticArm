"""Independent checks of the LiDAR OCC snapshot and policy's horizontal support patches."""
from collections import defaultdict
import gzip
from hashlib import sha256
import json
import math
import re


NATIVE = 'native_horizontal_contact_v1'
CONTINUOUS = 'continuous_plane_contact_v2'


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
                               if not p.get('non_bearing') and p.get('support_valid', True)
                               and abs(p['z_container'] - z) <= 1e-9])
        x, y = zip(*((x0 + (i+.5)*pitch, y0 + (j+.5)*pitch) for i,j in cells))
        result.append(dict(columns=len(cells), z_m=z,
                           over_prior_footprint=int(intersects_xy(prior, x, y).sum()),
                           in_policy_support=int(intersects_xy(patches, x, y).sum())))
    return dict(connected_regions=len(groups), largest_occupied_regions=result)


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _number(value):
    _require(type(value) in (int, float) and math.isfinite(value), 'invalid support number')
    return value


def _vector(values, size=3):
    _require(isinstance(values, list) and len(values) == size, 'invalid geometry vector')
    return tuple(_number(v) for v in values)


def _bounds(row, *, flat=False):
    lo, hi = _vector(row['lower']), _vector(row['upper'])
    _require(lo[0] < hi[0] and lo[1] < hi[1] and
             (lo[2] == hi[2] if flat else lo[2] < hi[2]), 'invalid support bounds')
    return lo, hi


def _digest(value):
    _require(isinstance(value, str) and re.fullmatch('[0-9a-f]{64}', value), 'invalid evidence digest')
    return value


def _area(target, face):
    lo, hi = target
    a, b = face
    dx = min(hi[0], b[0]) - max(lo[0], a[0])
    dy = min(hi[1], b[1]) - max(lo[1], a[1])
    return dx*dy if dx > 1e-12 and dy > 1e-12 else 0.


def _disjoint(faces):
    """A column can supply known area once, across all layers and clearance."""
    active = []
    for lo, hi in sorted(faces, key=lambda face: face[0][0]):
        active = [(a, b) for a, b in active if b[0] > lo[0]]
        if any(a[1] < hi[1] and b[1] > lo[1] for a, b in active):
            raise ValueError('overlapping support faces')
        active.append((lo, hi))


def support(geometry, placement, source, box=None):
    """Replay the recorded wire policy. Native archives predate the policy field."""
    try:
        _require(isinstance(source, str) and source and not source.startswith('hypothetical:')
                 and ';' not in source and geometry['identity'] == source, 'unbound support')
        _require(all(isinstance(geometry[k], list) for k in ('supports', 'placed', 'blocked')),
                 'invalid support collections')
        _bounds(placement)
        _require(.5 < _number(geometry['min_support_ratio']) <= 1
                 and 0 <= _number(placement['support_ratio']) <= 1, 'invalid support ratio')
        for patch in geometry['supports']:
            _require(patch['observed'] is True and patch['authority'] == source
                     and 'predicted' not in patch, 'unbound support')
            lo, _ = _bounds(patch, flat=True)
            _require(lo[2] == _number(patch['z_container']), 'support height mismatch')
        policy = geometry.get('support_policy', NATIVE)
        if policy == CONTINUOUS:
            return _continuous_support(geometry, placement, source, box)
        _require(policy == NATIVE and placement.get('support_policy', NATIVE) == NATIVE
                 and geometry.keys().isdisjoint({'support_thresholds', 'elevation_evidence_digest'})
                 and placement.keys().isdisjoint({'layer_id', 'elevation_evidence_digest',
                                                  'predicted_settlement_interval_m'})
                 and all(p.keys().isdisjoint({'support_valid', 'physical_z_container', 'layer_id',
                                              'elevation_evidence_digest'}) for p in geometry['supports']),
                 'mixed support policy')
        return _native_support(geometry, placement, source)
    except (KeyError, TypeError, AttributeError, OverflowError) as exc:
        raise ValueError('malformed support evidence') from exc


def _native_support(geometry, placement, source):
    from shapely.geometry import box
    from shapely.ops import unary_union

    lower = placement['lower']
    footprint = box(*lower[:2], *placement['upper'][:2])
    levels = defaultdict(list)
    contact = []
    for patch in geometry['supports']:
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
    if (not contact or not footprint.area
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


def _target_bounds(scene, placement, box):
    lo, hi = target = _bounds(placement)
    low, high = _bounds(scene['hull'])
    margin = _number(scene.get('hull_margin_m', 0.))
    inset = _number(scene.get('eval_placement_inset_m', 0.))
    clearance = _number(scene.get('top_clearance_m', 0.))
    _require(scene['frame'] == 'container_absolute' and min(margin, inset, clearance) >= 0.
             and low[2] <= lo[2] and hi[2] <= high[2]-max(margin, clearance)+1e-12
             and all(low[k]+margin+inset-1e-12 <= lo[k] and hi[k] <= high[k]-margin-inset+1e-12
                     for k in (0, 1)), 'outside support hull')
    for plane in scene.get('hull_planes', []):
        normal = _vector(plane['normal'])
        peak = sum(n * (hi[k] if n >= 0 else lo[k]) for k, n in enumerate(normal))
        _require(peak <= _number(plane['offset'])-margin*math.hypot(*normal)+1e-12, 'outside hull plane')
    pose = placement['container_from_box']
    center = _vector(pose['translation'])
    q = _vector(pose['quaternion_xyzw'], 4)
    yaw = _number(placement['directed_yaw_deg'])
    _require(isinstance(box, dict) and box.get('id') == placement['box_id'], 'support box mismatch')
    width, depth, height = _vector(box['dimensions_wdh'])
    size = (depth, width, height) if yaw in (90, 270) else (width, depth, height)
    _require(min(size) > 0 and all(abs(hi[k]-lo[k]-size[k]) <= 1e-9 for k in range(3)),
             'support box dimensions mismatch')
    _require(yaw in (0, 90, 180, 270) and abs(math.hypot(*q)-1.) < 1e-10
             and abs(q[0])+abs(q[1]) < 1e-10
             and abs(math.remainder(2*math.atan2(q[2], q[3])-math.radians(yaw), 2*math.pi)) <= 1e-9
             and all(abs(center[k]-(lo[k]+hi[k])/2) <= 1e-9 for k in range(3)), 'placement pose mismatch')
    return target


def _check_direction(direction):
    _require(isinstance(direction, dict) and direction['kind'] in ('body_slope', 'wheel_ends')
             and -math.pi < _number(direction['yaw_rad']) <= math.pi
             and 0 <= _number(direction['uncertainty_rad']) < math.pi/2
             and 0 <= _number(direction['confidence']) <= 1, 'invalid bearing direction')


def _check_alternation(carried, yaw_deg, contact):
    """The carried bearing is in the box frame. Prior bearings are in container coordinates."""
    heading = math.radians(yaw_deg) + carried['yaw_rad']
    for _, _, patch in contact:
        prior = patch.get('measured_direction')
        _require(prior, 'undirected contact')
        tolerance = carried['uncertainty_rad'] + prior['uncertainty_rad']
        separation = abs(math.remainder(heading-prior['yaw_rad'], 2*math.pi))
        _require(tolerance < math.pi/2 and math.pi-separation <= tolerance+1e-12,
                 'stack direction mismatch')


def _physical_layer(patch, scene, owners):
    """Validate each native face before deciding whether it can bear this box."""
    limits = scene['support_thresholds']
    floor, ceiling = scene['hull']['lower'][2], scene['hull']['upper'][2]
    z = patch['z_container']
    _require(floor <= z <= ceiling and 'non_bearing' not in patch, 'invalid native face')
    base = {'lower', 'upper', 'z_container', 'observed', 'authority'}
    if z == floor:
        source = patch.get('source', 1)
        _require(patch.keys() <= base | {'floor_only', 'source'} and patch.get('floor_only', True) is True
                 and type(source) is int and source == 1, 'invalid floor support')
        return 0
    _require(type(patch['support_valid']) is bool and 'floor_only' not in patch, 'invalid support flag')
    if not patch['support_valid']:
        _require(patch.keys() == base | {'support_valid'}, 'invalid blocking face')
        return None
    layer = patch['layer_id']
    _require(type(layer) is int and layer > 0 and type(patch['source']) is int and patch['source'] == 1
             and patch['elevation_evidence_digest'] == scene['elevation_evidence_digest'],
             'invalid physical provenance')
    owner = owners[patch['owner_id']]
    _require(abs(owner['upper'][2]-z) <= .03 and all(
        owner['lower'][k] <= patch['lower'][k] and patch['upper'][k] <= owner['upper'][k]
        for k in (0, 1)), 'invalid support owner')
    height = _number(patch['physical_z_container'])
    _require(floor < height <= ceiling
             and 0 <= _number(patch['plane_rms_m']) <= limits['max_plane_rms_m']
             and 0 <= _number(patch['mean_var_z_m2']) <= limits['max_plane_rms_m']**2
             and 0 <= _number(patch['tilt_rad']) <= limits['max_plane_tilt_rad']
             and _number(patch['max_settlement_m']) == limits['max_predicted_settlement_m']
             and abs(_number(patch['settlement_m'])-max(0., z-height)) <= 1e-12,
             'invalid physical plane')
    if 'measured_direction' in patch:
        _check_direction(patch['measured_direction'])
    return layer


def _check_layers(heights, band):
    """Peel the densest coplanar band, preferring higher bands on ties, then number by height."""
    remaining = sorted((z, layer) for layer, samples in heights.items() for z in samples)
    groups = []
    while remaining:
        left = start = stop = 0
        for right, (z, _) in enumerate(remaining, 1):
            while z > remaining[left][0]+band:
                left += 1
            if right-left >= stop-start:
                start, stop = left, right
        if stop-start == 1:
            groups.extend([row] for row in remaining)
            break
        groups.append(remaining[start:stop])
        del remaining[start:stop]
    for index, group in enumerate(sorted(groups), 1):
        _require(all(layer == index for _, layer in group), 'physical layer identity mismatch')


def _clearance(scene, target):
    """Model cells can prove clearance, never contact. Check the retained solids first."""
    from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
    from luggage_packing.placement_geometry import boxes_overlap, rotation

    lo, hi = target
    center = [(a+b)/2 for a, b in zip(lo, hi)]
    half = [(b-a)/2 for a, b in zip(lo, hi)]
    for block in scene['blocked']:
        a, b = _bounds(block)
        state = block.get('state', 0)
        _require(type(state) is int and state in (0, 2), 'invalid blocked state')
        tolerance = PENETRATION_TOLERANCE_M if state == 2 else 1e-12
        _require(any(a[k] >= hi[k]-tolerance or b[k] <= lo[k]+tolerance for k in range(3)),
                 'blocked placement')

    solids = []
    if scene['placed']:
        _digest(scene['cargo_scene_sha256'])
    for item in scene['placed']:
        solid = item['collision']
        pose = solid['pose']
        size = _vector(solid['dimensions'])
        _digest(solid['digest'])
        _require(type(solid['version']) is int and solid['version'] > 0 and min(size) > 0,
                 'invalid retained cargo')
        q = _vector(pose['quaternion_xyzw'], 4)
        _require(abs(sum(x*x for x in q)-1.) <= 1e-10, 'invalid cargo orientation')
        shape = (_vector(pose['translation']), size, rotation(q))
        _require(not boxes_overlap([center], half, *shape, penetration_tolerance_m=PENETRATION_TOLERANCE_M)[0],
                 'retained cargo overlaps placement')
        solids.append(shape)

    pitch = _number(scene['surface_pitch_m'])
    origin = (*_vector(scene['surface_origin_xy'], 2), scene['hull']['lower'][2])
    _require(pitch > 0, 'invalid surface pitch')
    if 'clearance_columns' not in scene:
        return [], solids
    _require(solids and scene['clearance_columns'], 'missing clearance source')
    cells, columns = [], []
    for column in scene['clearance_columns']:
        a, b = _bounds(column, flat=True)
        _require(column['authority'] == scene['identity'] and origin[2] < a[2] < scene['hull']['upper'][2],
                 'invalid clearance authority')
        for point in (a, b):
            for coordinate, start in zip(point, origin):
                index = (coordinate-start)/pitch
                _require(abs(index-round(index)) < 1e-9, 'misaligned clearance')
        nx, ny = (round((b[k]-a[k])/pitch) for k in (0, 1))
        _require(min(nx, ny) > 0 and len(cells)+nx*ny <= 65536, 'invalid clearance extent')
        cells.extend((a[0]+(x+.5)*pitch, a[1]+(y+.5)*pitch, a[2]-.5*pitch)
                     for x in range(nx) for y in range(ny))
        columns.append((a, b))
    hits = [boxes_overlap(cells, [pitch/2+2e-12]*3, *solid) for solid in solids]
    _require(all(any(row) for row in zip(*hits)), 'unexplained clearance column')
    return columns, solids


def _cargo_bottom(target, owners, solids, highest, ceiling):
    """Local altitude includes retained boxes only where the footprint intersects the solid."""
    from luggage_packing.placement_geometry import boxes_overlap
    lo, hi = target
    for item, (center, size, axes) in zip(owners, solids, strict=True):
        top = item['upper'][2]
        if highest < top <= ceiling and _area(target, (item['lower'], item['upper'])):
            highest = top
        half_z = sum(abs(axis)*d for axis, d in zip(axes[2], size))/2
        top = center[2]+half_z
        if highest < top <= ceiling:
            middle = [(lo[0]+hi[0])/2, (lo[1]+hi[1])/2, center[2]]
            half = [(hi[0]-lo[0])/2, (hi[1]-lo[1])/2, half_z]
            if boxes_overlap([middle], half, center, size, axes)[0]:
                highest = top
    return highest


def _continuous_support(scene, placement, source, box):
    digest = _digest(scene['elevation_evidence_digest'])
    limits = scene['support_thresholds']
    _require(placement['support_policy'] == CONTINUOUS and placement['elevation_evidence_digest'] == digest
             and placement['support_authority'] == source+';' and scene['min_support_ratio'] >= .6
             and set(limits) == {'max_predicted_settlement_m', 'contact_upper_epsilon_m',
                                 'coplanarity_band_m', 'max_plane_rms_m', 'max_plane_tilt_rad'}
             and all(_number(v) >= 0 for v in limits.values()) and limits['max_plane_tilt_rad'] < math.pi/2,
             'invalid continuous support policy')
    lo, hi = target = _target_bounds(scene, placement, box)
    bottom = lo[2]
    raised = bottom > scene['hull']['lower'][2]+1e-9
    if raised or 'bearing_direction' in box:
        _check_direction(box.get('bearing_direction'))
    footprint = (hi[0]-lo[0])*(hi[1]-lo[1])
    owners = {item['id']: item for item in scene['placed']}
    _require(len(owners) == len(scene['placed']) and all(isinstance(k, str) and k for k in owners)
             and isinstance(placement['box_id'], str) and placement['box_id']
             and placement['box_id'] not in owners, 'invalid placed identities')
    for owner in owners.values():
        _bounds(owner)
    spans, layers, levels = defaultdict(list), defaultdict(list), defaultdict(list)
    directions = {}
    faces = []
    known = 0.
    highest = -math.inf
    for patch in scene['supports']:
        face = (patch['lower'], patch['upper'])
        faces.append(face)
        layer = _physical_layer(patch, scene, owners)
        if layer:
            spans[layer].append(patch['physical_z_container'])
            direction = patch.get('measured_direction')
            _require(directions.setdefault(patch['owner_id'], direction) == direction,
                     'conflicting owner directions')
        z = patch['z_container']
        if layer is not None:
            levels[z].append((face[1][0]-face[0][0])*(face[1][1]-face[0][1]))
        area = _area(target, face)
        if not area:
            continue
        highest = max(highest, z)
        _require(z <= bottom+1e-9, 'native face above bottom')
        if raised and patch.get('floor_only'):
            continue
        known += area
        if layer is None or raised != (layer > 0):
            continue
        drop = bottom-patch['physical_z_container'] if raised else 0.
        if -limits['contact_upper_epsilon_m']-1e-12 <= drop <= limits['max_predicted_settlement_m']+1e-12:
            layers[layer].append((area, max(0., drop), patch))
    _check_layers(spans, limits['coplanarity_band_m'])
    columns, solids = _clearance(scene, target)
    for column in columns:
        faces.append(column)
        area = _area(target, column)
        if raised and area:
            _require(column[0][2] <= bottom+1e-12, 'clearance above bottom')
            highest = max(highest, column[0][2])
            known += area
    _disjoint(faces)
    _require(not raised or known >= footprint*(1.-1e-12), 'unknown area below stack')

    layer = max(layers, key=lambda k: sum(row[0] for row in layers[k]), default=None)
    _require(type(placement['layer_id']) is int and layer == placement['layer_id']
             and placement.get('stack_alternated', False) is raised, 'support layer mismatch')
    contact = layers[layer]
    area = sum(a for a, _, _ in contact)
    ratio = area/footprint
    _require(ratio >= scene['min_support_ratio']-1e-9
             and abs(ratio-placement['support_ratio']) <= 1e-9, 'support coverage mismatch')
    if raised:
        _check_alternation(box['bearing_direction'], placement['directed_yaw_deg'], contact)
        ceiling = max(spans[layer])+limits['max_predicted_settlement_m']
        highest = _cargo_bottom(target, scene['placed'], solids, highest, ceiling+1e-12)
    _require(abs(highest-bottom) <= 1e-9, 'unsupported collision bottom')
    drops = [d for _, d, _ in contact]
    interval = [min(drops), max(drops)]
    recorded = _vector(placement['predicted_settlement_interval_m'], 2)
    _require(0 <= recorded[0] <= recorded[1] and all(
        abs(a-b) <= 1e-12 for a, b in zip(interval, recorded)), 'settlement mismatch')
    return dict(support_plane_z_m=bottom, contact_area_m2=area, footprint_m2=footprint,
                support_patches=len(contact), prior_boxes=len(owners), layer_id=layer,
                support_policy=CONTINUOUS, elevation_evidence_digest=digest,
                predicted_settlement_interval_m=interval,
                directed_patches=sum('measured_direction' in p for p in scene['supports']),
                blocking_regions=len(scene['blocked']),
                support_levels=[dict(z_m=z, patches=len(parts), area_m2=sum(parts))
                                for z, parts in sorted(levels.items())])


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
