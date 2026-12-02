"""Callable search boundaries shared by serial and request-local schedulers.

The caller owns deadlines, ordering, admission and result adoption. Each method
performs one named boundary with the original port inputs. A local witness or
geometric connection is never an execution certificate.
"""
from luggage_planning.joint_operation.contracts import (
    JointOperationPlan, OperationBarrier, seal_operation_plan,
)


class OperationSearchSteps:
    def __init__(self, endpoints, connections, certification, *, aperture_router=None):
        self.endpoints = endpoints
        self.connections = connections
        self.certification = certification
        self.aperture_router = aperture_router

    def solve_local(self, candidate, *, request_id, deadline, cancelled, timing):
        return timing.call('local_paths', self.endpoints.solve, candidate,
            request_id=request_id, deadline=deadline, cancelled=cancelled)

    def connect_align(self, candidate, start, goal, *, request_id, deadline,
                      cancelled, timing):
        return timing.call('align_connection', self.connections.connect,
            candidate.scenes.pick, start, goal, request_id=request_id,
            deadline=deadline, cancelled=cancelled)

    def connect_carry(self, candidate, start, goal, *, request_id, deadline,
                      cancelled, timing, trace):
        kwargs = dict(request_id=request_id, deadline=deadline, cancelled=cancelled)
        if self.aperture_router is None:
            return timing.call('carry_connection', self.connections.connect,
                candidate.scenes.carry, start, goal, **kwargs)
        return timing.call('carry_connection', self.aperture_router.connect,
            candidate, start, goal, trace=trace, **kwargs)

    @staticmethod
    def assemble(identity, candidate, start, pick, place, align, carrying, *,
                 carry_required, velocity_scale, acceleration_scale, time_leg,
                 timing, trace):
        paths = (("align", "pick", align), ("pick_contact", "pick", pick.incoming),
                 ("pick_lift", "carry", pick.outgoing), ("carry", "carry", carrying),
                 ("place_release", "carry", place.incoming),
                 ("place_retreat", "retreat", place.outgoing))
        legs = timing.call('time_parameterization', lambda: tuple(
            time_leg(name, phase, rows, identity, velocity_scale, acceleration_scale,
                     required_positions=carry_required if name == 'carry' else ())
            for name, phase, rows in paths))
        trace.append(('timed_legs', [(leg.name, len(leg.knots),
            leg.knots[-1].time_from_start_ns) for leg in legs]))
        draft = JointOperationPlan(identity, candidate.candidate_id, "pending-native-certification",
            candidate.world_from_pick_box, candidate.world_from_pick_tool,
            candidate.world_from_release_box, candidate.world_from_release_tool,
            candidate.world_from_settled_box, candidate.predicted_attachment,
            start, legs, (OperationBarrier(2, "attachment_confirmed"),
                          OperationBarrier(5, "release_confirmed")), "")
        # Structural checks precede spending native certification work.
        return seal_operation_plan(draft)

    def certify(self, draft, candidate, *, deadline, cancelled, timing, cached=False):
        stage = 'cached_whole_chain_certification' if cached else 'whole_chain_certification'
        return timing.call(stage, self.certification.certify, draft, candidate,
                           deadline=deadline, cancelled=cancelled)
