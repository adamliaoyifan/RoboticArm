# 2026-10-24 -- Layout method family review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Recommend a new-generation structural-candidate-first design with unchanged authoritative hard gates, cheap adjacency ranking and a lazy exhaustive-grid fallback. Do not authorize simultaneous EP+EMS+HM implementation or promise subsecond performance. This is a design recommendation, not a runnable dispatch.

EDT scalar thresholding is circular-footprint clearance, not exact arbitrary-yaw rectangular feasibility. Rectangle orientation requires its own footprint configuration-space/erosion treatment. EMS rectangles may overlap: their areas cannot be summed as unique fragmentation area, and a small EMS can overlap a useful larger one. Heightmap/unknown/support-ratio/chamfer constraints prevent geometric EMS alone proving support. EP candidates are heuristic proposals, not a guaranteed O(number-of-boxes) complete solution set. Local exact window extrema/difference algorithms may change asymptotic work; GPU is not the only semantics-preserving route. Wang/Hauser 2019 explicitly describes resolution-complete search and prioritized fallback; HM scoring alone does not imply sparse structural-point generation.

For a proposed new generation, prioritize wall/hull, measured box edges and observed support-boundary candidates; retain exact envelope, gap, support, tilt, unknown, hull and trajectory certification. No structural candidate or route found is not BIN_FULL. Fallback evaluates grid candidates lazily under the same request budget and reports coverage; budget exhaustion is explicit. Heavy F/P may be omitted only as an explicit new score policy, never silently under the old policy digest. Measure missed feasible opportunities and route attempts, not only candidate reduction. Require descriptor-bearing chamfer tests before benchmarking or product deployment.

## Pointers

- /tmp/elfin-placement-cost-dispatch/docs/plans/PLACEMENT_COST_PARALLEL_G2_20261023.md
- https://www.cirrelt.ca/documentstravail/cirrelt-2007-41.pdf
- https://hauserlab.web.illinois.edu/papers/ICRA2019-Wang-BinPacking.pdf
- https://scipy.github.io/devdocs/reference/generated/scipy.ndimage.distance_transform_edt.html
