"""Isolated, held-start, three-leg native validation. No operation issuance port."""
from dataclasses import dataclass
from time import monotonic

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, JointKnot, OperationLeg
from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
from luggage_planning.joint_operation.planner import _connection_rows, timed_operation_leg
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits

from luggage_planning.placement_prior.contracts import Snapshot, Transform

from .held_scene import Q_HOLD

VELOCITY_SCALE = .2
ACCELERATION_SCALE = .1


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

    def prepare(self, case, target, request_id, deadline, trace):
        candidate = case.candidate(target)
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
            connection = self.stack.connections.connect(carry, Q_HOLD, positions[0],
                request_id=f'{request_id}-carry-{index}', deadline=deadline, cancelled=never_cancelled)
            outcome.update(connection=connection.reason, checked_states=connection.checked_states)
            rows = _connection_rows(connection, Q_HOLD, positions[0])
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
            certificates = []
            checking = monotonic()
            cutoff = min(deadline, checking+2.)
            for scene, leg in zip((carry, carry, retreat), legs):
                proof = self.validator.certify(scene, leg, digest, deadline=cutoff, cancelled=never_cancelled)
                if not proof.accepted or not proof.certificate_id:
                    outcome['reason'] = proof.reason
                    break
                certificates.append(proof.certificate_id)
            outcome.update(certificate_ids=certificates, verify_s=monotonic()-checking)
            if len(certificates) == 3 and monotonic() <= cutoff:
                return Route(target, legs, carry, retreat, digest, tuple(certificates))
        return None
