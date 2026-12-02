"""Read-only carried placement over the complete-operation native core.

The caller supplies already admitted slots; this module neither enumerates nor
scores placements. Release is a hypothetical scene transition for certification
only. The result has no permission to detach or execute.
"""
import hashlib
from types import SimpleNamespace

from luggage_planning.joint_operation.planner import timed_operation_leg, _connection_rows
from luggage_planning.standalone.planner import SnapshotMotionPlan


class CarriedPlacementPlanner:
    def __init__(self, model, endpoints, aperture, certifier, *, velocity_scale, acceleration_scale):
        self.model, self.endpoints, self.aperture, self.certifier = model, endpoints, aperture, certifier
        self.velocity_scale, self.acceleration_scale = velocity_scale, acceleration_scale

    def plan(self, candidate, start, *, request_id, stamp_ns, deadline, trace):
        evidence = self.endpoints.solve_place(candidate, request_id=request_id,
            deadline=deadline, cancelled=lambda:False)
        trace.append(('place_endpoints', candidate.candidate_id, evidence.reason))
        if not evidence.complete:
            raise ValueError('PLACE_ENDPOINTS:'+evidence.reason)
        identity = SimpleNamespace(request_id=request_id,
            scene_revision=candidate.scenes.carry.scene_revision, robot_state_stamp_ns=stamp_ns)
        for branch in evidence.place_branches:
            if (not self.model.matches(branch.incoming[-1], candidate.world_from_release_tool)
                    or not self.model.matches(branch.incoming[0], candidate.place_entry)
                    or not self.model.matches(branch.outgoing[-1], candidate.place_retreat)):
                trace.append(('place_endpoint_fk', branch.branch_id, 'MISMATCH'))
                continue
            connection = self.aperture.connect(candidate, start, branch.incoming[0],
                request_id=request_id+':'+branch.branch_id, deadline=deadline,
                cancelled=lambda:False, trace=trace)
            rows = _connection_rows(connection, start, branch.incoming[0])
            if rows is None:
                trace.append(('carry_connection', branch.branch_id, connection.reason))
                continue
            legs, certificates = [], []
            inputs = (('carry', 'carry', rows, candidate.scenes.carry, connection.required_positions),
                ('place_release', 'carry', branch.incoming, candidate.scenes.carry, ()),
                ('place_retreat', 'retreat', branch.outgoing, candidate.scenes.retreat, ()))
            for name, phase, path, snapshot, required in inputs:
                leg = timed_operation_leg(name, phase, path, identity,
                    self.velocity_scale, self.acceleration_scale, required_positions=required)
                if name == 'carry' and not self.aperture.has_leg_plane_witness(leg, candidate):
                    trace.append(('opening_witness', branch.branch_id, 'MISSING'))
                    break
                digest = hashlib.sha256(repr((snapshot.identity,
                    candidate.predicted_attachment.digest(), leg)).encode()).hexdigest()
                receipt = self.certifier.certify(snapshot, leg, digest,
                    deadline=deadline, cancelled=lambda:False)
                if not receipt.accepted or not receipt.certificate_id:
                    trace.append(('timed_certification', name, receipt.reason))
                    break
                legs.append(leg)
                certificates.append(receipt.certificate_id)
            else:
                return SnapshotMotionPlan(tuple(legs), tuple(certificates), candidate.predicted_attachment.digest())
        raise ValueError('NO_CERTIFIED_CARRIED_PLACEMENT')
