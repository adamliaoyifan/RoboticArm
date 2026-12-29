"""Build offline fixture inputs. Only the current row's inputs go to an adapter.

Run with PYTHONPATH=src/luggage_description /usr/bin/python3
src/luggage_decision_core/test/fixed_base_cases.py --out NEW_DIRECTORY.
Each load state is an independent snapshot, never a claimed placement history.
"""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
import math
from pathlib import Path

from luggage_description import scene_tf_config_utils as tf
from luggage_description.container_geometry import contains_oriented_box

DEPLOY = Path(__file__).resolve().parents[2] / 'luggage_description/config/scene_tf_deploy_update.yaml'
LAYOUTS = {
    'current': ('development', 0., 0.),
    'base': ('development', .10, 0.),
    'platform': ('development', 0., .10),
    'joint': ('development', -.10, .10),
    'cal1': ('holdout', .035, -.085),
    'cal2': ('holdout', .035, .075),
}
SIZES = {'carryon': [.55, .40, .25], 'small': [.45, .32, .20],
         'large': [.65, .45, .30], 'new': [.51, .36, .23]}
ARRIVALS = {
    'development': [(0., 0., 0), (0., .10, 0), (.04, -.05, 20)],
    'holdout': [(-.07, .06, -13), (.08, .03, 11), (-.02, -.08, 23)],
}
SEQUENCES = {
    'development': (['carryon'] * 3, ['small', 'large', 'carryon']),
    'holdout': (['new'] * 3, ['large', 'new', 'small']),
}


def scene_for(config, layout, arrival):
    scene = deepcopy(config)
    source = scene['pickup_source']
    if not (tf.pedestal_enabled(scene) and tf.pickup_platform_enabled(scene)
            and source['parent'] == 'pickup_platform_top'):
        raise ValueError('expected pedestal and platform-local pickup')
    for key, offset in [('pedestal', 'base_y_m'), ('pickup_platform', 'platform_y_m')]:
        scene[key]['translation'][1] += layout[offset]
        if any(scene[key]['rotation_rpy'][:2]):
            raise ValueError('tilted fixture')
    source['translation'] = [*arrival['xy_platform_top'], 0.]
    source['rotation_rpy'] = [0., 0., arrival['yaw_rad']]
    return scene


def station(scene):
    tf.require_horizontal_container_scene(scene)
    if any(math.cos(angle) < 0 for angle in tf.origin_in_world(scene)[1][:2]):
        raise ValueError('inverted container')
    return dict(base_world=list(tf.robot_base_in_world(scene)),
                platform_world=list(tf.pickup_platform_in_world(scene)),
                platform_size=tf.pickup_platform_config(scene)['size'],
                pickup_world=list(tf.pickup_source_in_world(scene)),
                container_world=list(tf.origin_in_world(scene)),
                geometry_hash=tf.container_inner_geometry_descriptor(scene)['geometry_hash'])


def occupancy(stage, floor_z_container):
    def block(x0, y0, z0, x1, y1, z1):
        return dict(lower_container=[x0, y0, floor_z_container + z0],
                    upper_container=[x1, y1, floor_z_container + z1])

    supports, blocked, unknown = [], [], []
    if stage in ('half', 'late'):
        height = .72 if stage == 'half' else 1.30
        supports = [block(-.72, -.95, 0., .08, .54, height),
                    block(.08, -.95, 0., .72, .54, 1.35)]
        blocked = [block(.12, .64, .22, .70, .80, .65)]
    elif stage == 'stepped':
        supports = [block(-.60, -.85, 0., .60, .40, .38),
                    block(-.15, -.80, .38, .55, .35, .73)]
    elif stage == 'narrow':
        blocked = [block(-.74, -.96, 0., -.59, -.48, 1.50),
                   block(-.74, .04, 0., -.59, .52, 1.50)]
    elif stage == 'occluded':
        blocked = [block(.10, -.85, 0., .38, -.64, .93)]
        unknown = [block(.38, -.85, 0., .70, -.64, .93)]
    elif stage == 'sealed':
        blocked = [block(-.74, -.98, 0., -.60, .54, 1.58)]
    elif stage != 'empty':
        raise ValueError('unknown load state')
    return dict(supports=supports, blocked=blocked, unknown=unknown)


def cases(config):
    floor_z_container = tf.container_inner_geometry(config).floor_z

    def make(name, size, pose, stage, *, index=1, mix=None, fault=None):
        group, base, platform = LAYOUTS[name]
        run = f"{name}-{mix or fault or 'paired'}"
        case_id = f'{run}-{index}' if mix else run
        sequence = f'{group}-{mix}' if mix else run
        layout = dict(base_y_m=base, platform_y_m=platform)
        x, y, degrees = pose
        arrival = dict(xy_platform_top=[x, y], yaw_rad=math.radians(degrees))
        fixed = station(scene_for(config, layout, arrival))
        dims = SIZES[size].copy()
        contact = [0., .04, -.03][index-1]
        start = [1.88, 1.86, 1.90][index-1]
        box = dict(dimensions_wdh=dims, mass_kg=2., contact_offset_box_m=[contact, 0., dims[2]/2])
        view = dict(source='synthetic', frame='world', map_revision=index, required_revision=index)
        inputs = dict(station=fixed, arrival=arrival, box=box, occupancy=occupancy(stage, floor_z_container),
                      observation=view, start_joints_rad=[start, -1.78, -1.04, 4.45, 1.77, 1.84])
        if fault == 'missing_frame':
            view['frame'] = None
        elif fault == 'stale_map':
            view['map_revision'] = index - 1
        elif fault == 'timeout':
            inputs['budget_s'] = 0.
        elif fault == 'collision':
            inputs['obstacle_center_world'] = fixed['pickup_world'][0][:2] + [
                fixed['pickup_world'][0][2] + dims[2]/2]
            inputs['obstacle_size'] = [.1, .1, .1]
        control = None if fault is None else dict(kind=fault)
        if fault == 'platform_mismatch':
            control['reuse_from'] = 'cal1-paired'
        elif fault == 'certificate_mismatch':
            control['replace_trajectory_knot_ns'] = 1
        elif fault == 'interval_overrun':
            control['required_to_available_ratio'] = 1.01
        return dict(case_id=case_id, split=group, layout_id=name, layout=layout,
                    run_id=run, index=index, sequence_id=sequence, mix=mix or 'fixed',
                    size_id=size, stage=stage, source='synthetic', seed=100 + index,
                    inputs=inputs, control=control)

    for name, (group, _, _) in LAYOUTS.items():
        stages = ('empty', 'half', 'late') if group == 'development' else ('stepped', 'narrow', 'occluded')
        for mix, sizes in zip(('fixed', 'mixed'), SEQUENCES[group], strict=True):
            for i, (size, pose, stage) in enumerate(zip(sizes, ARRIVALS[group], stages, strict=True), 1):
                yield make(name, size, pose, stage, index=i, mix=mix)
    for fault in ('missing_frame', 'stale_map', 'no_solution', 'timeout', 'collision'):
        stage = 'sealed' if fault == 'no_solution' else 'empty'
        yield make('current', 'carryon', (0., 0., 0), stage, fault=fault)
    yield make('cal1', 'new', (0., .08, 0), 'empty')
    yield make('cal2', 'new', (0., -.08, 0), 'empty', fault='platform_mismatch')
    yield make('cal1', 'new', ARRIVALS['holdout'][0], 'empty', fault='certificate_mismatch')
    yield make('cal2', 'new', ARRIVALS['holdout'][1], 'empty', fault='interval_overrun')


def validate_occupancy(load, hull):
    bases = []
    for role in ('supports', 'blocked', 'unknown'):
        for block in load[role]:
            lo, hi = block['lower_container'], block['upper_container']
            center = [(a+b)/2 for a, b in zip(lo, hi)]
            size = [b-a for a, b in zip(lo, hi)]
            if not contains_oriented_box(hull, center, size):
                raise ValueError('outside container geometry')
            if role == 'supports':
                if any(all(lo[i] < top[i] and hi[i] > bottom[i] for i in range(3))
                       for bottom, top in bases):
                    raise ValueError('overlapping supports')
                if lo[2] != hull.floor_z and not any(
                        lo[2] == top[2] and all(bottom[i] <= lo[i] < hi[i] <= top[i] for i in (0, 1))
                        for bottom, top in bases):
                    raise ValueError('unsupported tier')
                bases.append((lo, hi))


def validate_cases(rows, config):
    hull = tf.container_inner_geometry(config)
    seen, owners, runs = set(), {}, {}
    layouts, sequences = {}, {}

    def bind(key, group):
        if owners.setdefault(key, group) != group:
            raise ValueError(f'split leakage: {key[0]}')

    for row in rows:
        if row['case_id'] in seen:
            raise ValueError('duplicate case ID')
        seen.add(row['case_id'])
        group = row['split']
        if group not in SEQUENCES:
            raise ValueError('unknown split')
        for key in ('layout_id', 'sequence_id', 'run_id'):
            bind((key, row[key]), group)
        inputs = row['inputs']
        if set(inputs) - {'station', 'box', 'arrival', 'observation', 'occupancy',
                          'start_joints_rad', 'budget_s', 'obstacle_center_world', 'obstacle_size'}:
            raise ValueError('unexpected decision input')
        scene = inputs['station']
        layout = row['layout']
        bind(('station', layout['base_y_m'], layout['platform_y_m']), group)
        if layouts.setdefault(row['layout_id'], layout) != layout:
            raise ValueError('layout changed')
        if scene != station(scene_for(config, layout, inputs['arrival'])):
            raise ValueError('station disagrees with fixture')
        runs.setdefault(row['run_id'], []).append(row)
        box = inputs['box']
        w, d, h = box['dimensions_wdh']
        if [w, d, h] != SIZES[row['size_id']] or box['mass_kg'] != 2.:
            raise ValueError('box WDH or mass')
        u, v, z = box['contact_offset_box_m']
        if abs(u) > w/2 or abs(v) > d/2 or z != h/2:
            raise ValueError('contact off top face')
        arrival = inputs['arrival']
        x, y = arrival['xy_platform_top']
        c, s = abs(math.cos(arrival['yaw_rad'])), abs(math.sin(arrival['yaw_rad']))
        if (2*abs(x) + w*c + d*s > scene['platform_size'][0]
                or 2*abs(y) + w*s + d*c > scene['platform_size'][1]):
            raise ValueError('unsupported pickup footprint')
        if len(inputs['start_joints_rad']) != 6 or not all(map(math.isfinite, inputs['start_joints_rad'])):
            raise ValueError('expected six joints')
        validate_occupancy(inputs['occupancy'], hull)
    for run in runs.values():
        if [r['index'] for r in run] != list(range(1, len(run)+1)):
            raise ValueError('nonconsecutive arrival index')
        order = tuple(r['size_id'] for r in run)
        bind(('order', order), run[0]['split'])
        if sequences.setdefault(run[0]['sequence_id'], order) != order:
            raise ValueError('sequence changed')
        mix = 'fixed' if len(set(order)) == 1 else 'mixed'
        if any(r['mix'] != mix or r['layout_id'] != run[0]['layout_id']
               or r['sequence_id'] != run[0]['sequence_id'] for r in run):
            raise ValueError('inconsistent run')


def encode(item):
    return json.dumps(item, sort_keys=True, separators=(',', ':'), allow_nan=False)


def generate(out):
    config = tf.load_scene_tf_config(DEPLOY)
    rows = list(cases(config))
    validate_cases(rows, config)
    split = dict(schema='fixed-base-v1', scene=DEPLOY.name, scene_sha256=sha256(DEPLOY.read_bytes()).hexdigest(),
                 installation_range=None, offline_offsets_world={r['layout_id']: r['layout'] for r in rows},
                 joint_names=[f'elfin_joint{i}' for i in range(1, 7)])
    for group in SEQUENCES:
        split[group] = [r['case_id'] for r in rows if r['split'] == group]
    out.mkdir(parents=True, exist_ok=False)
    files = {'cases.jsonl': ''.join(encode(row)+'\n' for row in rows),
             'development.jsonl': ''.join(encode(row)+'\n' for row in rows if row['split'] == 'development'),
             'split.json': encode(split)+'\n'}
    checksums = []
    for name, content in files.items():
        data = content.encode()
        (out/name).write_bytes(data)
        checksums.append(f'{sha256(data).hexdigest()}  {name}\n')
    (out/'SHA256SUMS').write_text(''.join(checksums))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    generate(parser.parse_args().out)
