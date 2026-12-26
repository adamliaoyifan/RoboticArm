"""Isolated, held-start, three-leg native validation. No operation issuance port."""
from dataclasses import dataclass, replace
from time import monotonic
from itertools import product

import math
import numpy as np

from luggage_description.placement_rotation import placement_rotation
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, JointKnot, OperationLeg
from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
from luggage_planning.joint_operation.planner import JointSeedHint, _connection_rows, timed_operation_leg
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits

from luggage_planning.placement_prior.contracts import Snapshot, Transform

from .held_scene import Q_HOLD, WORLD, with_feedback
from .workload import INNER

VELOCITY_SCALE = .2
ACCELERATION_SCALE = .1
# Fixed TCP at (-.61, .10, 1.31), yaw -30 degrees, outside the front opening.
Q_APPROACH = (1.1132470015, -1.8676793947, 2.0401201959, -1.7436628691, -1.5645231699, -1.5047502411)


def approach_hint(model, wdh, entry):
    """Cheap side-wall preview for route selection only. No edge is cleared by this probe."""
    width, depth, height = wdh
    corners = np.array(list(product((-width/2, width/2), (-depth/2, depth/2), (0., height), (1.,)))).T
    front = WORLD.translation[0] + INNER[0]/2
    for q in np.linspace(Q_HOLD, entry, 17)[1:-1]:
        xyz = model.urdf.tcp(tuple(q), model.path) @ corners
        if np.any((xyz[0] <= front) & (np.abs(xyz[1]) >= INNER[1]/2)):
            return Q_APPROACH
    return None


@dataclass(frozen=True)
class Trial:
    request_id: str
    scene_revision: str
    robot_state_stamp_ns: int = 1_000_000_000


@dataclass(frozen=True)
class Route:
    target: Transform
    legs: tuple
    carry: Snapshot
    predicted_retreat: Snapshot
    digest: str
    certificates: tuple


def never_cancelled():
    return False


class NativeChecks:
    def __init__(self, stack):
        self.stack = stack
        self.local = NativeOperationPhasePort(stack.node, max_query_s=1.,
            recorder=lambda kind, raw: stack.record('place', kind, raw))
        vmax, amax = cartesian_joint_limits(VELOCITY_SCALE, ACCELERATION_SCALE)
        self.validator = NativeSinglePathCertificationPort(stack.node, stack.model,
            velocity_limits=(vmax,)*6, acceleration_limits=(amax,)*6, max_samples=50000,
            recorder=lambda kind, raw: stack.record('verify', kind, raw))
        if not all(p.client.wait_for_service(timeout_sec=3.) for p in (self.local, self.validator)):
            raise RuntimeError('NATIVE_PORT_UNAVAILABLE')

    def check_start(self, case):
        # No target or motion seed is consumed by this constant-state check.
        held = case.start_tcp.compose(case.tcp_from_box)
        scene = case.scenes(held).carry
        knots = tuple(JointKnot(Q_HOLD, (0.,)*6, (0.,)*6, (), ns) for ns in (0, 10_000_000))
        leg = OperationLeg('held_start', 'carry', case.name, scene.scene_revision,
                           1_000_000_000, OPERATION_JOINTS, knots)
        return self.validator.certify(scene, leg, input_key('hold', scene.identity, leg),
                                      deadline=monotonic()+2., cancelled=never_cancelled)

    def connect_carry(self, carry, wdh, goal, request_id, deadline, outcome, *, side_exit):
        hint = Q_APPROACH if side_exit else approach_hint(self.stack.model, wdh, goal)
        stops = (Q_HOLD, hint, goal) if hint else (Q_HOLD, goal)
        edges = []
        outcome.update(approach=hint, edges=edges)
        rows = [Q_HOLD]
        for index, (start, end) in enumerate(zip(stops, stops[1:])):
            scene = carry if index == 0 else with_feedback(carry, start)
            connection = self.stack.connections.connect(scene, start, end,
                request_id=f'{request_id}-{index}', deadline=deadline, cancelled=never_cancelled)
            edges.append(dict(reason=connection.reason, checked_states=connection.checked_states))
            edge = _connection_rows(connection, start, end)
            if edge is None:
                return None
            rows.extend(edge[1:])
        return tuple(rows)

    def certify_bundle(self, scenes, legs, digest, deadline):
        proofs = []
        for scene, leg in zip(scenes, legs, strict=True):
            proof = self.validator.certify(scene, leg, digest, deadline=deadline, cancelled=never_cancelled)
            proofs.append(proof)
            if not proof.accepted or not proof.certificate_id:
                break
        return tuple(proofs)

    def prepare(self, case, target, request_id, deadline, trace):
        candidate = case.candidate(target)
        rotation = placement_rotation(target.quaternion_xyzw)
        if rotation.pose_id == 'HWD':
            # A lateral release along X needs an alternative wrist branch.
            # Rotate wrist pitch by pi at the common approach, keeping the arm seed fixed.
            wrist = (*Q_APPROACH[:4], Q_APPROACH[4]-math.pi, 0.)
            candidate = replace(candidate, place_entry_seeds=(JointSeedHint('side_wrist', wrist),))
        evidence = self.local.solve_phase(candidate, 'PLACE', request_id=request_id,
                                         deadline=deadline, cancelled=never_cancelled)
        trace.update(local=evidence.reason, seeds=evidence.processed_seed_indices,
                     branches=len(evidence.branches), outcomes=[])
        identity = Trial(request_id, case.world.scene_revision)
        endpoints = (candidate.place_entry, candidate.world_from_release_tool, candidate.place_retreat)
        carry, retreat = candidate.scenes.carry, candidate.scenes.retreat
        for index, branch in enumerate(evidence.branches):
            outcome = dict(seed_indices=branch.seed_indices)
            trace['outcomes'].append(outcome)
            positions = (branch.incoming[0], branch.incoming[-1], branch.outgoing[-1])
            if not all(self.stack.model.matches(q, t) for q, t in zip(positions, endpoints)):
                outcome['reason'] = 'ENDPOINT_FK_MISMATCH'
                continue
            rows = self.connect_carry(carry, case.wdh, positions[0],
                f'{request_id}-carry-{index}', deadline, outcome,
                side_exit=rotation.depth_up)
            if rows is None:
                continue
            legs = tuple(timed_operation_leg(name, phase, path, identity,
                VELOCITY_SCALE, ACCELERATION_SCALE) for name, phase, path in (
                    ('carry', 'carry', rows), ('place_release', 'carry', branch.incoming),
                    ('place_retreat', 'retreat', branch.outgoing)))
            if (legs[0].knots[0].positions != Q_HOLD or
                    any(a.knots[-1].positions != b.knots[0].positions for a,b in zip(legs, legs[1:]))):
                outcome['reason'] = 'DISCONTINUOUS_ROUTE'
                continue
            digest = input_key('held-v1', target, carry.identity, retreat.identity, legs)
            checking = monotonic()
            cutoff = min(deadline, checking+2.)
            proofs = self.certify_bundle((carry, carry, retreat), legs, digest, cutoff)
            certificates = tuple(p.certificate_id for p in proofs if p.accepted and p.certificate_id)
            outcome.update(certificate_ids=certificates, verify_s=monotonic()-checking)
            if len(certificates) != len(proofs):
                outcome['reason'] = next(p.reason for p in proofs if not p.accepted or not p.certificate_id)
            elif len(proofs) >= len(legs) and monotonic() <= cutoff:
                return Route(target, legs, carry, retreat, digest, certificates)
        return None
