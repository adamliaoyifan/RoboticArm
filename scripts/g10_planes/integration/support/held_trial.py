"""Run a sealed S0 world with one held object, from selection to first map readback."""
from dataclasses import asdict
import json
import math
from time import monotonic

import numpy as np
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.release_map_invalidation import released_envelope_bounds
from luggage_planning.joint_operation.search_keys import input_key

from .feedback import replay
from .held_archive import HeldArchive
from .held_scene import Q_HOLD, WORLD, HeldCase, controlled_world, known_geometry, tcp, with_feedback
from .observed_release import observe_release, settle_body
from .selection import empty_map, select
from .workload import INNER, sizes


def save(path, record):
    def scalar(value):
        if isinstance(value, np.generic):
            return value.item()
        raise TypeError(type(value).__name__)
    path.write_text(json.dumps(record, default=scalar, allow_nan=False, indent=2))


class ReplayWorld:
    def __init__(self, native, case, initial, route, folder, deadline, *, landing_z=0., observer=observe_release):
        self.native = native
        self.landing_z, self.observer = landing_z, observer
        self.case, self.initial, self.route = case, initial, route
        self.folder, self.deadline = folder, deadline
        self.current = route.carry
        self.released = None
        self.obstacle = None
        self.trace = []

    def revalidate(self, index, leg, actual):
        expected = self.route
        digest = input_key('held-v1', expected.target, expected.carry.identity,
                           expected.predicted_retreat.identity, expected.legs)
        if (digest != expected.digest or leg != expected.legs[index]
                or (index == 2) != (self.released is not None)
                or max(abs(a-b) for a,b in zip(leg.knots[0].positions, actual)) > .01):
            return False
        self.current = with_feedback(self.current, actual)
        proofs = self.native.certify_bundle((self.current,), (leg,),
            input_key('feedback', digest, index, actual, self.current.identity),
            min(self.deadline, monotonic()+2.))
        self.trace.append(dict(leg=leg.name, actual=actual, checks=[asdict(p) for p in proofs]))
        return bool(proofs) and all(p.accepted and p.certificate_id for p in proofs)

    def release_world(self, actual):
        if self.released is not None:
            raise ValueError('ALREADY_RELEASED')
        released = WORLD.inverse().compose(tcp(self.native.stack.model, actual)).compose(self.case.tcp_from_box)
        settled, fall_ns, _, _ = settle_body(released, self.case.wdh, self.landing_z)
        self.current = self.case.scenes(WORLD.compose(settled)).retreat
        self.current = with_feedback(self.current, actual, obstacle=self.obstacle)
        scene = decode_scene(self.current.scene_cdr)
        if (scene.robot_state.attached_collision_objects
                or sum(o.id == self.case.name for o in scene.world.collision_objects) != 1):
            raise ValueError('INCONSISTENT_RELEASE_SCENE')
        self.released = released
        # The observer expires the declaration before exporting its next snapshot.
        bounds = released_envelope_bounds(known_geometry(self.case.wdh), settled)
        self.trace.append(dict(invalidated_region=bounds, drop_ns=fall_ns,
                               retired_source=self.initial.source.content_sha256))
        (self.folder/'retained.cdr').write_bytes(self.current.scene_cdr)

    def close(self, fault=None):
        if self.case.world.surface_cdr != self.initial.surface.surface_cdr:
            raise ValueError('SOURCE_CHANGED')
        if self.initial.source.verified_empty_sha256:
            raise ValueError('UNSUPPORTED_VERIFIED_EMPTY_AUTHORITY')
        observation_fault = fault in ('old', 'missing', 'occluded', 'offset', 'wrong_top', 'before_settle')

        if fault == 'blocked_retreat':
            self.obstacle = tcp(self.native.stack.model, self.route.legs[-1].knots[-1].positions)

        def observe(release_ns, settled_ns, actual):
            archive = HeldArchive(with_feedback(self.current, actual),
                self.case.name, self.route.digest, self.deadline, self.folder, refuse=fault == 'failed_archive')
            archive.finalize_world()
            if not archive.finalized:
                raise ValueError('MISSING_CARGO_ARCHIVE')
            return self.observer(self.released, self.route.target, self.case.wdh, inner=INNER,
                fault=fault if observation_fault else None, path=self.folder/'observed',
                release_ns=release_ns, settled_ns=settled_ns, initial=self.initial)

        controller_fault = None if observation_fault or fault in ('blocked_retreat', 'failed_archive') else fault
        result = replay(self.route.legs, Q_HOLD, revalidate=self.revalidate, deadline=self.deadline,
                        release_world=self.release_world, observe=observe, fault=controller_fault)
        save(self.folder/'feedback.json', result)
        save(self.folder/'revalidation.json', self.trace)
        return result


def prepare_inputs(native, names):
    initial = empty_map(inner=INNER)
    world = controlled_world(native.stack, initial)
    origin = tcp(native.stack.model, Q_HOLD)
    cases = {}
    directory = native.stack.directory
    (directory/'base.cdr').write_bytes(world.scene_cdr)
    (directory/'surface.cdr').write_bytes(initial.surface.surface_cdr)
    (directory/'active.bin').write_bytes(bytes(initial.volume.active))
    (directory/'states.bin').write_bytes(initial.volume.states)
    catalog = sizes()
    for name in sorted(names, key=lambda x: x != 'large'):
        wdh = catalog[name]
        case = HeldCase(name, wdh, world, origin)
        receipt = native.check_start(case)
        volume = math.prod(wdh)
        record = dict(name=name, scenario_id='controlled_empty', seed=20261226, wdh=wdh,
            box_from_tcp=asdict(case.tcp_from_box.inverse()), source=asdict(initial.source),
            base=input_key('initial', decode_scene(world.scene_cdr)), model=world.model_hash,
            surface=initial.surface.identity, q_hold=Q_HOLD, dq_hold=(0.,)*6,
            world_from_container=asdict(WORLD), world_from_tcp=asdict(origin),
            tcp_from_box=asdict(case.tcp_from_box), check=asdict(receipt),
            mass_kg=min(23.,max(2.,volume*(119.7+468.5*volume))), com=(0.,)*3)
        save(directory/f'{name}-initial.json', record)
        if not receipt.accepted:
            raise ValueError('UNVERIFIED_START:'+name+':'+receipt.reason)
        cases[name] = case
    return initial, cases


def run_one(native, initial, case, direction, label, *, fault=None):
    folder = native.stack.directory/label
    folder.mkdir()
    pose, yaw = direction
    started = monotonic()
    row = dict(label=label, name=case.name, pose=pose, yaw=yaw, fault=fault,
               record_begin=len(native.stack.records), planned=False, complete=False,
               source=initial.source.content_sha256, model=case.world.model_hash)
    attempts, selection = [], {}
    try:
        targets = select(initial, case.wdh, pose_id=pose, yaw_deg=yaw, diagnostics=selection,
                         geometry=known_geometry(case.wdh))
        row.update(selection_s=monotonic()-started, candidates=len(targets))
        save(folder/'selection.json', selection)
        deadline = min(started+35., monotonic()+30.)
        for index, target in enumerate(targets):
            if monotonic() >= deadline:
                break
            trace = dict(target=asdict(target))
            attempts.append(trace)
            route = native.prepare(case, target, f'{label}-{index}', deadline, trace)
            if route is None:
                continue
            row.update(planned=True, prepare_s=monotonic()-started, chosen=index,
                       verify_s=trace['outcomes'][-1]['verify_s'], target=asdict(target))
            save(folder/'path.json', dict(digest=route.digest, certificates=route.certificates,
                target=asdict(route.target), legs=[asdict(leg) for leg in route.legs]))
            feedback = ReplayWorld(native, case, initial, route, folder, monotonic()+60.).close(fault)
            observation = feedback['observation'] or {}
            row.update(complete=feedback['accepted'], state=feedback['state'],
                       reason=observation.get('reason') or feedback['reason'],
                       release_count=feedback['release_count'], retained_count=feedback['retained_count'],
                       elapsed_virtual_s=feedback['virtual_ns']/1e9)
            break
        if not row['planned']:
            reason = selection['reason'] or 'NO_CERTIFIED_PATH_IN_SHORTLIST'
            if attempts and all(a['local'] == 'NO_LOCAL_BRANCH' for a in attempts):
                reason = 'NO_LOCAL_BRANCH_IN_SHORTLIST'
            if monotonic() >= deadline:
                reason = 'PREPARATION_BUDGET_EXHAUSTED'
            row.update(prepare_s=monotonic()-started, reason=reason, state='holding', release_count=0)
    finally:
        save(folder/'attempts.json', attempts)
        row.update(wall_s=monotonic()-started, record_end=len(native.stack.records))
        save(folder/'outcome.json', row)
    return row
