"""Closed-loop tests for directed and upright placement on controlled worlds."""
from dataclasses import asdict, replace
from hashlib import sha256
import signal
from time import monotonic

from rclpy.serialization import serialize_message

from g10_planes.elevation.held_views import observe_placed, observe_support
from luggage_description.placement_rotation import placement_rotation
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.scenes import _box
from luggage_planning.placement_prior.contracts import Transform

from .held_scene import WORLD, known_geometry
from .held_trial import ReplayWorld, save
from .raised_case import PADS, bind_case, map_case, measured_query
from .recovery import Offer, Search, support_gap, tool_gap
from .selection import select
from .workload import AUTO


SHELF = (('A', (-.20,-.46,.56,.22), .25975),)
# These brackets intersect the descending load above the nominal release box.
BRACKETS = {
    'shift': ((.05,-.570,.40), (.04,.010,.02)),
    'turn': ((.05,0.,.40), (.04,1.20,.02)),
}


def fixture(case, scenario):
    if scenario not in BRACKETS:
        return case
    centre, size = BRACKETS[scenario]
    scene = decode_scene(case.world.scene_cdr)
    pose = WORLD.compose(Transform(centre, (0.,0.,0.,1.)))
    scene.world.collision_objects.append(_box('fixture-'+scenario, size, pose, 'world'))
    raw = serialize_message(scene)
    return replace(case, world=replace(case.world, scene_cdr=raw,
                                      scene_content_hash=sha256(raw).hexdigest()))


def floor_catalog(initial, case, direction, prefer_wdh, folder):
    # Separate recovery request from the unchanged automatic policy control.
    if prefer_wdh and direction == AUTO:
        requests = [('WDH',0), ('DWH',90), ('WDH',180), ('DWH',270)]
    else:
        requests = [direction]
    for index, (pose, degrees) in enumerate(requests):
        detail = {}
        targets = select(initial, case.wdh, pose_id=pose, yaw_deg=degrees, diagnostics=detail,
                         geometry=known_geometry(case.wdh), limit=8//len(requests))
        save(folder/f'catalog-{index}.json', detail)
        for target in targets:
            yield Offer(target)


class Placement:
    def __init__(self, native, empty, case, scenario, label, binary, *, missing_tool_cell=None):
        self.missing_tool_cell = missing_tool_cell
        self.native, self.empty = native, empty
        self.case, self.scenario, self.label = fixture(case, scenario), scenario, label
        self.folder = native.stack.directory/label
        self.folder.mkdir()
        self.binary = binary
        self.pads = PADS[case.name] if scenario in ('single','cross') else ()
        self.reserve = None
        self.view = (empty, None, ())
        self.query = None
        self.details = {}
        if scenario in ('fresh', 'unrelated'):
            from g10_planes.elevation.held_increment import start_increment
            self.pads = SHELF
            self.view, provider = start_increment(self.folder/'input', binary, pads=self.pads)

            def reserve(gap):
                save(self.folder/'gap.json', asdict(gap))
                self.query.revoked = True
                def expired(*_):
                    raise TimeoutError('INCREMENT_TIMEOUT')
                # Only the private CLI main thread owns this provider.
                old = signal.signal(signal.SIGALRM, expired)
                try:
                    signal.setitimer(signal.ITIMER_REAL, min(20., self.search.deadline-monotonic()))
                    return provider(scenario)
                finally:
                    signal.setitimer(signal.ITIMER_REAL, 0.)
                    signal.signal(signal.SIGALRM, old)
            self.reserve = reserve
        elif self.pads:
            self.view = observe_support(self.folder/'input', binary, pads=self.pads)

    def catalog(self, view):
        snapshot, heights, _ = view
        if not self.pads:
            yield from floor_catalog(snapshot, self.case, self.search.direction, self.prefer_wdh, self.folder)
            return
        base = bind_case(self.case, snapshot)
        self.query = measured_query(base, snapshot, heights, self.pads, self.label)
        self.context = dict(owner=self.query.owner, task=self.label, case=base, snapshot=snapshot,
                            heights=heights)
        self.details.clear()
        for i, target in enumerate(self.query.targets(self.search.direction)):
            verdict = self.query.assess(target, **self.context)
            self.details[target] = verdict
            save(self.folder/f'admission-{self.search.calls}-{i}.json', verdict)
            rotation = placement_rotation(target.quaternion_xyzw)
            gap = support_gap(verdict, snapshot.volume, heights,
                              rotation.extents(base.wdh)[:2], 'right')
            if self.missing_tool_cell and not self.search.calls:
                cell = self.missing_tool_cell(target)
                if cell is not None:
                    tool = tool_gap(verdict, snapshot.volume, cell, 'right')
                    if tool:
                        yield Offer(target, ('unknown_tool_clearance',), tool)
                        continue
            yield Offer(target, verdict['reasons'], gap)

    def solve(self, view, target, cutoff, trace):
        base, mapped, report = self.case, self.case, None
        index = len(self.search.attempts)
        if self.pads:
            base = self.query.case
            folder = self.folder/f'map-{index}'
            folder.mkdir()
            mapped, report = map_case(view[0], base, target, self.query.owner, folder)
        receipt = self.native.check_start(mapped)
        trace['start_check'] = asdict(receipt)
        if not receipt.accepted:
            raise ValueError('START_REFUSED')
        route = self.native.prepare(mapped, target, f'{self.label}-{index}', cutoff, trace)
        if not route:
            return None
        if self.pads:
            self.query.recheck(route.target, self.details[target], **self.context)
        return view, base, mapped, report, route

    def run(self, direction=AUTO, *, prefer_wdh=False):
        stack, folder = self.native.stack, self.folder
        self.search = search = Search(direction)
        self.prefer_wdh = prefer_wdh
        row = dict(label=self.label, scenario=self.scenario, pose=direction[0], yaw=direction[1],
                   name=self.case.name, fault=None, model=self.case.world.model_hash,
                   source=self.view[0].source.content_sha256, record_begin=len(stack.records),
                   planned=False, complete=False, state='holding', release_count=0, retained_count=0)
        audit = None
        try:
            solved = search.run(self.view, self.catalog, self.solve, self.reserve)
            row.update(prepare_s=monotonic()-search.start, reason=search.result, scans=search.calls,
                       solve_s=search.solve_s, scan_s=search.scan_s, attempted=len(search.attempts))
            if solved:
                view, base, mapped, report, route = solved
                snapshot, _, frames = view
                row.update(planned=True, target=asdict(route.target), source=snapshot.source.content_sha256,
                           verify_s=search.attempts[-1]['outcomes'][-1]['verify_s'])
                save(folder/'path.json', dict(digest=route.digest, certificates=route.certificates,
                     target=asdict(route.target), legs=[asdict(leg) for leg in route.legs]))
                header = dict(wdh=base.wdh, box_from_tcp=asdict(base.tcp_from_box.inverse()),
                              dimensions_xyz=snapshot.volume.dimensions_xyz, map=asdict(snapshot.source))
                options = {}
                if self.pads:
                    def observe(*args, inner, **kwargs):
                        return observe_placed(*args, frames=frames, pads=self.pads, binary=self.binary, **kwargs)
                    options.update(observer=observe, landing_z=self.pads[0][2])
                    header.update(support_z_container=self.details[route.target]['support']['bottom_z_container'])
                    (folder/'pre-states.bin').write_bytes(snapshot.volume.states)
                    (folder/'pre-sources.bin').write_bytes(snapshot.volume.evidence_sources)
                save(folder/'initial.json', header)
                feedback = ReplayWorld(self.native, mapped, snapshot, route, folder,
                    min(search.start+95., monotonic()+60.), **options).close()
                row.update(complete=feedback['accepted'], state=feedback['state'],
                           release_count=feedback['release_count'], retained_count=feedback['retained_count'],
                           reason=(feedback['observation'] or {}).get('reason') or feedback['reason'])
                audit = (stack, row, snapshot, base, report)
        finally:
            row.update(wall_s=monotonic()-search.start, record_end=len(stack.records))
            save(folder/'attempts.json', search.attempts)
            save(folder/'outcome.json', row)
        return row, audit
