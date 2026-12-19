"""Fair directed search over one immutable plane shortlist."""
from dataclasses import dataclass, fields
from itertools import zip_longest
import math

from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.placement_prior.contracts import PlacementCandidate
from luggage_planning.placement_prior.plane_study import _SUPPORT_FAILURES
from .contracts import _same_pose
from .planner import OperationCandidate


@dataclass(frozen=True)
class Target:
    rank: int
    proposal: object
    heading: int

    def placement(self):
        if self.heading not in self.proposal.headings_deg:
            raise ValueError('STUDY_HEADING_MISMATCH')
        window = self.proposal.window
        pose = window.pose(self.heading)
        return PlacementCandidate(f'study:{window.key}:{self.heading}', pose)


def compare(study, attempt, summary, stopped):
    queues, rows = [], []
    for heading in (0, 90, 180, 270):
        count = sum(heading in p.headings_deg and not p.window.depth_up for p in study.ranked)
        queue = [Target(study.ranked.index(p), p, heading)
                 for p in study.shortlist if heading in p.headings_deg and not p.window.depth_up]
        queues.append(queue)
        rows.append(dict(heading=heading, available=count, attempted=0, untried=count,
                         reason='UNTRIED' if count else 'NO_GEOMETRIC_WINDOW'))
    summary.update(directions=rows, truncated=study.truncated, comparison_complete=False)
    verified = []
    for group in zip_longest(*queues):
        for target, row in zip(group, rows):
            if target is None:
                continue
            if stopped():
                return None
            result, reason = attempt(target)
            row.update(attempted=row['attempted']+1, untried=row['untried']-1, reason=reason)
            if result:
                plan, candidate = result
                duration = sum(leg.knots[-1].time_from_start_ns for leg in plan.legs)
                key = target.rank, duration, target.heading, candidate.candidate_id
                verified.append((key, target, plan, candidate))
        if verified:
            if stopped() or any(row['available'] and not row['attempted'] for row in rows):
                return None
            summary['comparison_complete'] = True
            return min(verified, key=lambda value: value[0])[1:]
    return None


def manual_failure(trace):
    """Report a concrete blocking stage only when the planner supplied evidence."""
    for event in reversed(trace):
        if len(event) < 2:
            continue
        if event[1] in ('WHOLE_CHAIN_CERTIFICATION_REFUSED', 'LOCAL_EVIDENCE_REFUSED'):
            return event[1] + ':' + event[2]
        if event[1] in ('ALIGN_CONNECTION_MISS', 'CARRY_CONNECTION_MISS'):
            return event[1]
        if event[0] == 'local_phase_incomplete':
            return 'STUDY_' + event[2] + ':' + event[3]
    if not any(event[0] == 'candidate_scheduled' for event in trace):
        for event in trace:
            if event[0] == 'candidate_prefilter_rejected':
                return 'STUDY_PREFILTER:' + event[2]['reason']
        admissions = [event[2] for event in trace if event[0] == 'bound_placement_admission']
        if admissions and not any(item['accepted'] for item in admissions):
            return 'STUDY_ADMISSION:' + admissions[0]['reason']
        for event in trace:
            if event[0] != 'preparation_search_evidence':
                continue
            evidence = event[1]
            stage = evidence['furthest_stage']
            if stage == 'CONTACT_PROPOSAL' and not evidence['proposals_accepted']:
                reasons = evidence['proposal_reasons']
            elif stage == 'DIRECTED_QUALITY' and not evidence['quality_contacts_accepted']:
                reasons = evidence['quality_contact_reasons'] or evidence['quality_batch_reasons']
            else:
                continue
            if reasons:
                return stage + ':' + max(reasons, key=reasons.get)
    return 'SEARCH_INCOMPLETE'


class DirectedStudy:
    """One allowed pose. Keep production body checks even on support rejection."""

    def __init__(self, study, target, body, phases, *, manual=False):
        if (not 0 <= target.rank < len(study.ranked)
                or study.ranked[target.rank] != target.proposal
                or not manual and (target.proposal.window.depth_up or target.proposal not in study.shortlist)):
            raise ValueError('STUDY_RANK_MISMATCH')
        self.study, self.target, self.body = study, target, body
        self.pose = target.placement().container_from_box
        self.manual_side_pose = self.pose if manual and target.proposal.window.depth_up else None
        self.phases = phases
        self.result = None

    def __call__(self, candidate):
        target = self.body.container.inverse().compose(candidate.world_from_settled_box)
        geometry = candidate.predicted_attachment
        if not _same_pose(self.pose, target):
            raise ValueError('STUDY_TARGET_MISMATCH')
        if geometry.measured_dimensions_wdh != self.study.dimensions:
            raise ValueError('STUDY_PAYLOAD_MISMATCH')
        check = SelectedPoseAdmission(self.body.surface, self.study.dimensions,
            volume_verifier=self.body.volume, geometry=placement_geometry(geometry),
            release_gap_m=self.body.release_gap_m, obstacle_margin_xyz=self.body.margin,
            allow_depth_up=self.manual_side_pose is not None)
        detail = check.pose_verdict(target.translation, target.quaternion_xyzw)
        reason = detail['reason']
        detail['production_reason'] = 'nonhorizontal_placement_target' if self.manual_side_pose else reason
        if reason in _SUPPORT_FAILURES and not detail.get('penetration_columns'):
            pose = check.candidate(target.translation, math.radians(self.target.heading),
                                   depth_up=self.manual_side_pose is not None)
            reason = check.check_supported_body(pose, detail)
            detail.update(reason=reason, accepted=reason is None)
        return detail

    def materialize(self, snapshot, bound, *, pickup_object_id):
        scenes = self.phases(pickup_object_id=pickup_object_id,
            geometry=bound.predicted_attachment, world_from_pick_box=bound.world_from_pick_box,
            world_from_settled_box=bound.world_from_settled_box)
        if snapshot.identity != scenes.base_identity:
            raise ValueError('STUDY_PHASE_MISMATCH')
        return OperationCandidate(scenes=scenes,
            **{field.name: getattr(bound, field.name) for field in fields(bound)})

    def retain(self, plan, candidate):
        if candidate is None or candidate.candidate_id != plan.candidate_id:
            raise ValueError('STUDY_CANDIDATE_MISMATCH')
        self.result = (plan, candidate)
