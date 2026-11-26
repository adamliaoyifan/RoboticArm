"""One request's positions and grasp branches, with explicit unattempted work."""
from collections import Counter


class SearchAccounting:
    def __init__(self):
        self.positions = {}
        self.branches = {}

    def register(self, placement, *, floor, region):
        self.positions.setdefault(placement.slot_id, dict(
            position=placement.container_from_box.translation,
            orientation=placement.container_from_box.quaternion_xyzw,
            layer='floor' if floor else 'upper', region=region, attempted=False))

    def attempt(self, placement):
        self.positions[placement.slot_id]['attempted'] = True

    def branch(self, candidate, placement, *, status, reason=''):
        self.attempt(placement)
        self.branches[candidate.candidate_id] = dict(slot_id=placement.slot_id,
            geometry_digest=candidate.predicted_attachment.digest(),
            status=status, reason=reason)

    def record(self, *, adopted=None):
        if adopted in self.branches:
            self.branches[adopted]['status'] = 'adopted'
        counts = Counter(row['status'] for row in self.branches.values())
        attempted = sum(row['attempted'] for row in self.positions.values())
        spatial = {tuple(row['position']) for row in self.positions.values()}
        attempted_spatial = {tuple(row['position']) for row in self.positions.values() if row['attempted']}
        return dict(schema='preparation_search_accounting_v1',
            scope='retained nominal pool plus bound frontier and compact proposals',
            pose_count=len(self.positions), attempted_poses=attempted,
            unattempted_poses=len(self.positions)-attempted,
            position_count=len(spatial), attempted_positions=len(attempted_spatial),
            unattempted_positions=len(spatial-attempted_spatial),
            branch_count=len(self.branches), branch_status_counts=dict(counts),
            positions=self.positions, branches=self.branches,
            native_failures='join planner trace by candidate_id; untried is not unreachable')
