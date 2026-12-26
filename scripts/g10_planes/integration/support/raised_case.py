"""Two controlled nonempty worlds with independent optical and mechanical inputs."""
from dataclasses import asdict, replace
from hashlib import sha256
from time import monotonic

from rclpy.serialization import serialize_message

from g10_planes.elevation.held_views import observe_placed
from g10_planes.elevation.support.fixtures import controlled_body, controlled_load
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.placement_prior.contracts import Snapshot

from .held_maps import build_maps
from .held_scene import WORLD
from .held_trial import ReplayWorld, save
from .measured_admission import MeasuredAdmission


PADS = {
    'standard': (('A', (-.20, -.38, .56, .14), .25975),),
    'carryon': (('A', (-.02, -.42, .42, -.16), .25975),
                ('B', (-.02, -.08, .42, .18), .25975)),
}
DIRECTION = {'standard': ('WDH', 0), 'carryon': ('DWH', 90)}


def bind_case(case, snapshot):
    base = case.world
    source = snapshot.source
    return replace(case, world=Snapshot(source.scene_revision, source.map_revision,
        source.geometry_hash, base.model_hash, base.world_from_container,
        snapshot.surface.surface_cdr, base.scene_cdr))


def map_case(current, base, target, owner, folder):
    """Give local PLACE, both connections and actual retreat the same unmoved map."""
    def capture(name, cdr):
        (folder/(name+'-map.cdr')).write_bytes(cdr)
    maps = build_maps(current, base, WORLD.compose(target), owner=owner, capture=capture)
    save(folder/'map.json', maps.report)
    scene = decode_scene(base.world.scene_cdr)
    scene.world = decode_scene(maps.carry.scene_cdr).world
    raw = serialize_message(scene)
    world = replace(base.world, scene_cdr=raw, scene_content_hash=sha256(raw).hexdigest())
    mapped = replace(base, world=world)
    phases = mapped.scenes(WORLD.compose(target))
    for actual, reference in ((phases.carry, maps.carry), (phases.retreat, maps.retreat)):
        a, b = decode_scene(actual.scene_cdr), decode_scene(reference.scene_cdr)
        if (a.robot_state != b.robot_state or sorted(a.world.collision_objects, key=lambda o:o.id)
                != sorted(b.world.collision_objects, key=lambda o:o.id)):
            raise ValueError('REBUILT_MAP_DIFFERS')
    return mapped, maps.report


def measured_query(base, snapshot, heights, pads, label):
    return MeasuredAdmission(base, snapshot, heights, owner='controlled-optical', task=label,
        bodies=tuple(controlled_body(name, bounds) for name, bounds, _ in pads),
        load=controlled_load(base.wdh))


def compare_paths(query, target, context, folder):
    records = {}
    for mode, check in (('query', query.assess), ('auto', query.automatic),
                        ('manual', query.manual), ('recheck', query.recheck)):
        start = monotonic()
        if mode == 'recheck':
            details = check(target, records['query']['verdict'], **context)
        else:
            details = check(target, **context)
        records[mode] = dict(elapsed_s=monotonic()-start, verdict=details)
    save(folder/'admission.json', records)
    if any(r['verdict'] != details for r in records.values()):
        raise ValueError('SHARED_ADMISSION_DISAGREEMENT')
    return details, [r['elapsed_s'] for r in records.values()]


def run_raised(native, empty_case, snapshot, heights, frames, pads, binary, label):
    folder = native.stack.directory/label
    folder.mkdir()
    name = empty_case.name
    direction = DIRECTION[name]
    base = bind_case(empty_case, snapshot)
    context = dict(owner='controlled-optical', task=label, case=base, snapshot=snapshot, heights=heights)
    start = monotonic()
    query = measured_query(base, snapshot, heights, pads, label)
    target = next(query.targets(direction))
    catalog_s = monotonic()-start
    detail, hot = compare_paths(query, target, context, folder)
    if not detail['eligible']:
        raise ValueError('MEASURED_GUARD_REFUSED:'+str(detail['reasons']))
    (folder/'pre-states.bin').write_bytes(snapshot.volume.states)
    (folder/'pre-sources.bin').write_bytes(snapshot.volume.evidence_sources)
    case, report = map_case(snapshot, base, target, query.owner, folder)
    receipt = native.check_start(case)
    if not receipt.accepted:
        raise ValueError('BLOCKED_HELD_START')
    support_z = detail['support']['bottom_z_container']
    header = dict(wdh=base.wdh, dimensions_xyz=snapshot.volume.dimensions_xyz, box_from_tcp=asdict(base.tcp_from_box.inverse()),
                  support_z_container=support_z, map=asdict(snapshot.source), binding=query.identity,
                  start_check=asdict(receipt))
    save(folder/'initial.json', header)
    row = dict(label=label, name=name, pose=direction[0], yaw=direction[1], fault=None,
               source=snapshot.source.content_sha256, model=base.world.model_hash,
               record_begin=len(native.stack.records), catalog_s=catalog_s, hot_s=hot, support=detail['support']['support_ratio'],
               under_top_unknown=bytes(snapshot.volume.states).count(0), planned=False, complete=False,
               release_count=0, state='holding')
    trace = {}
    try:
        route = native.prepare(case, target, label, min(start+35.,monotonic()+30.), trace)
        row['prepare_s'] = monotonic()-start
        if route is None:
            row['reason'] = 'NO_VERIFIED_RAISED_ROUTE'
        else:
            row.update(planned=True, verify_s=trace['outcomes'][-1]['verify_s'])
            save(folder/'path.json', dict(digest=route.digest, certificates=route.certificates,
                 target=asdict(route.target), legs=[asdict(leg) for leg in route.legs]))
            renewed = query.recheck(route.target, detail, **context)
            if renewed != detail or not renewed['eligible']:
                raise ValueError('MEASURED_ADMISSION_REVOKED')

            def observe(*args, inner, **kwargs):
                return observe_placed(*args, frames=frames, pads=pads, binary=binary, **kwargs)
            feedback = ReplayWorld(native, case, snapshot, route, folder, min(start+95.,monotonic()+60.),
                                   landing_z=pads[0][2], observer=observe).close()
            obs = feedback['observation'] or {}
            row.update(complete=feedback['accepted'], state=feedback['state'],
                       release_count=feedback['release_count'], retained_count=feedback['retained_count'],
                       reason=obs.get('reason') or feedback['reason'], coverage=obs.get('coverage'))
    finally:
        row.update(record_end=len(native.stack.records), wall_s=monotonic()-start)
        save(folder/'attempts.json', [trace])
        save(folder/'outcome.json', row)
    return row, base, report, route
