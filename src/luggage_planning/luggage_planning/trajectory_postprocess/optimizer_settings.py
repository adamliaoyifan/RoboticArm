"""Explicit research settings. Defaults preserve the previously tested adapters."""
from dataclasses import dataclass, asdict
import json

@dataclass(frozen=True)
class OptimizerSettings:
    drake_minimum_samples: int = 3
    drake_major_iterations: int = 100
    trajopt_collision_mode: str = "discrete"
    project_exact_anchors: bool = False
    exact_robot_links: tuple = ()
    drake_refinement_rounds: int = 0
    drake_collision_clearance: float = 0.
    trajopt_segment_length: float = .1
    drake_solver: str = "snopt"
    decomposition_manifest: str = ""
    drake_total_iterations: int = 0

    def __post_init__(self):
        import math
        if type(self.drake_total_iterations) is not int or not 0 <= self.drake_total_iterations <= 1000000:
            raise ValueError("INVALID_DRAKE_TOTAL_ITERATIONS")
        if type(self.decomposition_manifest) is not str:
            raise ValueError("INVALID_DECOMPOSITION_MANIFEST")
        if self.drake_solver not in ("snopt", "ipopt"):
            raise ValueError("INVALID_DRAKE_SOLVER")
        if not math.isfinite(self.trajopt_segment_length) or not .001 <= self.trajopt_segment_length <= 1.:
            raise ValueError("INVALID_TRAJOPT_SEGMENT_LENGTH")
        if type(self.exact_robot_links) is not tuple or any(type(x) is not str or not x for x in self.exact_robot_links):
            raise ValueError("INVALID_EXACT_ROBOT_LINKS")
        if type(self.drake_refinement_rounds) is not int or not 0 <= self.drake_refinement_rounds <= 5:
            raise ValueError("INVALID_REFINEMENT_ROUNDS")
        if not math.isfinite(self.drake_collision_clearance) or not 0 <= self.drake_collision_clearance <= .01:
            raise ValueError("INVALID_PROPOSAL_CLEARANCE")
        if type(self.drake_minimum_samples) is not int or not 3 <= self.drake_minimum_samples <= 65:
            raise ValueError("INVALID_DRAKE_MINIMUM_SAMPLES")
        if type(self.drake_major_iterations) is not int or not 1 <= self.drake_major_iterations <= 2000:
            raise ValueError("INVALID_DRAKE_ITERATIONS")
        if self.trajopt_collision_mode not in ("discrete", "cast_continuous", "discrete_continuous"):
            raise ValueError("INVALID_TRAJOPT_COLLISION_MODE")
        if type(self.project_exact_anchors) is not bool:
            raise ValueError("INVALID_ANCHOR_PROJECTION")

    def serialize(self):
        return json.dumps(asdict(self), sort_keys=True)

    @classmethod
    def deserialize(cls, value):
        data=json.loads(value)
        if "exact_robot_links" in data:data["exact_robot_links"]=tuple(data["exact_robot_links"])
        return cls(**data)
