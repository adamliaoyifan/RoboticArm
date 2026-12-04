# Placement priority and bounded search research

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Discussion only; run measurements supplied by user, not independently re-audited.
Recommend hard feasibility plus lexicographic layout preference and separately
budgeted anytime search. Higher-ranked unfinished candidates are not rejected;
a retained certified incumbent is not proof of layout optimality. Exact bounds
from ARA* do not automatically apply to black-box motion feasibility.
Do not minimize all four distances to distant walls: preserve usable open space.
Unusable residual area for the current box is a proxy, not future-box impossibility.
Depth tolerances and gap-versus-area priority require an explicit specification.
No implementation or configuration changes.

## Pointers

- https://docs.gurobi.com/projects/optimizer/en/current/features/multiobjective.html
- https://constraints.cs.washington.edu/theory/hierarchies-92.html
- https://www.cirrelt.ca/documentstravail/cirrelt-2007-41.pdf
- docs/status/PLANNING_LOOP_TIMING_ROOTCAUSE_20261203.md
