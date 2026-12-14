"""Selected container-relative motion retained by the issuance owner."""
from dataclasses import dataclass
import math

from luggage_description.frame_transforms import rotate_vector


@dataclass(frozen=True)
class VerticalSelection:
    policy_digest: str
    release_gap_m: float
    crossing_above_settled_m: float
    entry_above_release_m: float
    retreat_above_release_m: float
    guide_id: str

    @classmethod
    def from_response(cls, response):
        return cls(**{key: getattr(response, key) for key in cls.__dataclass_fields__})

    def validate(self, policy):
        if self.policy_digest != policy.digest:
            raise ValueError('VERTICAL_POLICY_MISMATCH')
        values = (self.release_gap_m, self.crossing_above_settled_m,
                  self.entry_above_release_m, self.retreat_above_release_m)
        if (not all(type(v) in (float, int) and math.isfinite(v) for v in values)
                or self.release_gap_m not in policy.vertical.release_gap_candidates_m
                or not isinstance(self.guide_id, str) or not self.guide_id):
            raise ValueError('INVALID_VERTICAL_SELECTION')
        expected = {f'p{i}': (p.crossing_above_settled_m, p.entry_above_release_m,
                               p.retreat_above_release_m)
                    for i, p in enumerate(policy.vertical.profiles)}
        # The original high guides can shorten the 250 mm retreat to 150 mm.
        if self.guide_id in ('g0', 'g1', 'g2', 'g3', 'g4', 'g5', 'g6', 'g7', 'c0', 'c1', 'c2'):
            if (abs(self.entry_above_release_m - .15) > 1e-9
                    or min(abs(self.retreat_above_release_m-v) for v in (.15, .25)) > 1e-9
                    or abs(self.crossing_above_settled_m - (self.release_gap_m + .15)) > 1e-9):
                raise ValueError('UNAPPROVED_VERTICAL_GUIDE')
        elif self.guide_id not in expected or any(
                abs(a-b) > 1e-9 for a, b in zip(values[1:], expected[self.guide_id])):
            raise ValueError('UNAPPROVED_VERTICAL_GUIDE')

    def check_release(self, container, settled, released):
        delta = rotate_vector(container.quaternion_xyzw, (0., 0., self.release_gap_m))
        if (any(abs(b-a-d) > 1e-9 for a, b, d in zip(settled.translation, released.translation, delta))
                or abs(sum(a*b for a, b in zip(settled.quaternion_xyzw,
                                               released.quaternion_xyzw))) < 1.-1e-12):
            raise ValueError('RELEASE_SETTLED_POLICY_MISMATCH')


def node_policy(param, horizontal, vertical):
    """Pin the launch receipt once. Legacy nodes without a file use V2."""
    path = param('vertical_policy_file', '')
    digest = param('vertical_policy_digest', '')
    if not path and not digest:
        return None
    from .vertical_policy import load_policy
    policy = load_policy(path)
    if (not path or policy.digest != digest or
            (horizontal, vertical) != (policy.collision.collision_margin_m,
                                       policy.collision.vertical_collision_margin_m)):
        raise ValueError('VERTICAL_POLICY_LAUNCH_MISMATCH')
    if policy.vertical.mode == 'legacy':
        if policy.collision != load_policy(None).collision:
            raise ValueError('NONDEFAULT_MARGIN_REQUIRES_POLICY_BINDING')
        return None
    return policy
