"""Whole-carry search with soft opening hints and no fixed crossing sequence."""
import math
from scipy.spatial.transform import Rotation

from luggage_planning.joint_operation.aperture import ApertureRouter
from luggage_planning.joint_operation.aperture_crossings import crossing_witnesses
from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.native_work import native_work
from luggage_planning.placement_prior.contracts import Transform


class ApertureGuidedRouter(ApertureRouter):
    def work(self, candidate, start, goal, *, request_id, deadline, cancelled, trace, dependency_trace=None):
        scene = candidate.scenes.carry
        stopped = lambda: cancelled() or self.clock() >= deadline
        failed = lambda reason: GeometricConnection(False, False, reason)
        if stopped():
            return failed('CANCELLED_OR_DEADLINE')
        initial, end = (self._container_tool(scene, q) for q in (start, goal))
        if self.aperture.coordinates(end.translation)[0] < -self.model.position_tolerance_m:
            return failed('PLACEMENT_ENTRY_OUTSIDE_APERTURE')
        guides, jobs = [], []
        consumed_guides = []
        if not self._already_inside(candidate, initial):
            reference = scene.world_from_container.inverse().compose(candidate.world_from_release_tool)
            headings = []
            for heading in range(4):
                rotation = Rotation.from_rotvec(self.aperture.axes[:, 2]*(heading*math.pi/2))
                target = Transform(reference.translation,
                    tuple((rotation*Rotation.from_quat(reference.quaternion_xyzw)).as_quat()))
                region = self.aperture.region(candidate.predicted_attachment, target)
                points = self.aperture.proposals(region, end.translation, self.max_points)
                headings.append((target.quaternion_xyzw, points))
            # Four current-scene IK calls maximum, visiting headings before
            # expanding another point/seed. These are hints, never route legs.
            for point_index in range(self.max_points):
                for seed_index in range(self.max_seeds):
                    for heading, (quaternion, points) in enumerate(headings):
                        if point_index >= len(points):
                            continue
                        gate = Transform(points[point_index], quaternion)
                        seeds = self._seeds(gate, start, goal)
                        if seed_index < len(seeds):
                            jobs.append((heading, point_index, seeds[seed_index], gate))
                            if len(jobs) == 4:
                                break
                    if len(jobs) == 4:
                        break
                if len(jobs) == 4:
                    break
            for index, (heading, point, (seed_name, seed), gate) in enumerate(jobs):
                if stopped():
                    return failed('CANCELLED_OR_DEADLINE')
                tag = request_id+f':soft-guide:{heading}:{point}:{seed_name}:{index}'
                result = yield native_work('aperture_ik', self.ik.refine, scene,
                    scene.world_from_container.compose(gate), seed, request_id=tag,
                    deadline=deadline, cancelled=cancelled)
                trace.append(('aperture_soft_guide', tag, result.complete, result.success, result.reason))
                if result.complete and result.success and tuple(result.joints) not in guides:
                    guides.append(tuple(result.joints))
                    consumed_guides.append(result)
        trace.append(('aperture_sampling', '50_PERCENT_GLOBAL_50_PERCENT_GUIDED' if guides
                      else 'NO_CURRENT_GUIDES_GLOBAL_ONLY', len(guides), len(jobs)))
        result = yield from self._inside_work(scene, start, goal, trace=trace,
            request_id=request_id+':soft-carry', deadline=deadline, cancelled=cancelled,
            guide_positions=tuple(guides), dependency_trace=dependency_trace)
        if not result.success or not result.complete:
            return result
        complete, reason, witnesses = crossing_witnesses(result.positions, self.aperture,
            candidate.predicted_attachment, lambda q:self._container_tool(scene,q), stopped=stopped)
        trace.append(('aperture_actual_crossings', complete, reason, witnesses))
        if not complete or not witnesses and not self._already_inside(candidate, initial):
            return failed(reason if not complete else 'APERTURE_CROSSING_WITNESS_MISSING')
        # Keep the original fully checked rows. Interpolated FK roots are
        # diagnostic witnesses, not newly checked geometric trajectory rows.
        return (dependency_trace.derive(result, result, *consumed_guides)
                if dependency_trace is not None else result)

    def has_leg_plane_witness(self, leg, candidate, *, deadline=math.inf, cancelled=lambda:False):
        # Existing carry timing is monotone rest-to-rest on each original joint
        # segment. Reject a foreign spline rather than assume that property.
        if any(len(knot.velocities)!=6 or len(knot.accelerations)!=6
               or any(v != 0 for v in (*knot.velocities, *knot.accelerations)) for knot in leg.knots):
            return False
        scene = candidate.scenes.carry
        complete, _, witnesses = crossing_witnesses(tuple(k.positions for k in leg.knots),
            self.aperture, candidate.predicted_attachment, lambda q:self._container_tool(scene,q),
            stopped=lambda:cancelled() or self.clock()>=deadline)
        initial = self._container_tool(scene, leg.knots[0].positions)
        return complete and (bool(witnesses) or self._already_inside(candidate, initial))
