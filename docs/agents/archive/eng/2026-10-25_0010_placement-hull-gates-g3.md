- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PLACEMENT-GRID-LAYOUT-20261023
- subtask: HULL-GATES
- base_revision: e90bddb7 (product code fd8f57a1)
- plan_revision: e90bddb7
- started_at: 2026-10-25T00:00:00+08:00
- completed_at: 2026-10-25T01:20:00+08:00

## Summary

Evidence-first chamfer/final-containment unit, dispatch
2026-10-24_2356 (supplement e90bddb7). Ran the real offline selection
chain before signing any bug, and independent oracles before touching
the kernel. Found and fixed three proven defects, one negative repro,
one policy record: (1) H5 -- the frozen `_rect_corners` crossed order
walks a bowtie, so SAT edge normals lose the width axis; diagonally
separated rectangles read as overlapping (3550 sampled false
positives at 0/5/45/90 deg, independent OBB interval oracle); fixed
to convex order (false-positive-only change, SAT itself exact). (2)
H3-D1b -- hull_margin=0.01 charged the floor, so an EMPTY deployment
ULD answered BIN_FULL (1470/1470 windows outside_hull); fixed via
`contains_oriented_box(floor_margin=0)` (new kernel kwarg mirroring
the planner validator's never-the-floor rule). (3) H3-D1a + mode
split -- final placements now use full closed-hull containment (-X
door face included, margin enforced); route transit keeps
`contains_oriented_box_through_aperture` (sole product caller was
`_hull_legal`, switched). Negative repro: at production margin 0 no
feasible final slot escapes the hull (grid enumeration bounds windows
inside the inner AABB) -- the feared protruding final slot is
unreachable today. (4) H1 -- solver `_surface_hull` no longer
silently degrades a present-but-invalid descriptor to rectangle
semantics (named HULL_DESCRIPTOR_INVALID). H2 center domain matches
an independent half-space oracle to 1e-9 across the frozen matrix;
H4 support/chamfer separation pinned. Same-layer clearance growth
measured as a direction-dependent mixed norm (2c..2.83c) -- labeled
POLICY, unchanged.

## Requirement

- Parent plan 33ba6745 §6 (H1-H5); dispatch supplement e90bddb7:
  full-chain counterexample first, independent OBB evidence first,
  evidence-bounded repairs only, no simulation/perf campaign, offline
  regression green, no shared-install rebuild.

## Changed

- `src/luggage_description/luggage_description/container_geometry.py`
  (contains_oriented_box floor_margin; _within_closed_faces_floored)
- `src/luggage_packing/luggage_packing/placement_solver.py`
  (_rect_corners convex order; _hull_legal final-containment mode;
  _surface_hull fail-closed on invalid descriptor)
- `docs/architecture/placement.md` (hull-gate + rect-order section)
- `src/luggage_packing/test/test_placement_hull_gates.py` (new, 30
  tests incl. 2 live: real node adapter + full ComputePlacement
  service round trip)

Commits 4b51f9da (fixes) + 777924a1 (tests) on
agent/eng/placement-hull-g3; clean tree.

## Verification

- New matrix 30/30 (exit 0, full log in evidence pytest/).
- Baselines on fixed code: solver/atlas/reason_codes/fixture/
  corridor/ems/free_space/scoring + description geometry/crop/
  scene_tf = 146/146; broad run 160/163 where the 3 failures
  (packing_replay/value_estimator catalog distribution) reproduce
  identically on pristine e90bddb7 -- pre-existing, untouched.
- Base repro: same matrix on pristine e90bddb7 -> 6 failed = exactly
  the defect set (log + counterexamples.json under evidence
  base_repro/).
- PROCESS DEVIATION (user-ruled 2026-10-25, listed separately): the
  live ROS service timing below ran a real ROS process stack, which
  e90bddb7 S1 forbids; no separate authorization record exists, so it
  is informational only and NOT "within authorization". Wording
  corrections: the 5 samples at res 0.01 (7.8-7.9s) each exceed the 5s
  target but formal P95 is not_evaluated (n<30); this is the placement
  ROS service chain only -- no route search/certification/execution,
  no loaded-box performance, not the full packing chain.
- Live timing: P95 0.097s@0.05 (n=30) / 0.779s@0.02 (n=30) / max
  7.942s@0.01 (n=5, P95 not_evaluated). Pure offline solve_placement
  chain: 0.03s@0.05 / 0.5s@0.02 / 6.4-7.0s@0.01 on real 0/5/20-box
  loads.
- Dependency check for STRUCTURAL-CORE dispatch: 777924a1 verified
  usable as the passing dependency (fixes on e90bddb7, counterexample
  evidence complete, baselines zero new failures) -- see evidence
  REPORT.md.

## Result

- pass -- all unit gates met: frozen matrix green, zero new baseline
  failures, counterexamples persisted and fixed on top, entry-point
  inventory for STRUCTURAL-CORE delivered in the evidence REPORT.
  Note: the goal tail asked for full-chain simulation + new-method
  performance numbers; simulation is outside this unit's frozen
  authorization (e90bddb7 §1) and STRUCTURAL-CORE is undispatched, so
  the delivered performance evidence is the offline chain timing
  table above. STRUCTURAL-CORE must be dispatched separately and bind
  to 777924a1.

## Pointers

- docs/status/evidence/occ_owner_b1/placement_hull_gates_g3_20261024/
  (REPORT.md, base_repro/, pytest/, chain_timing.{json,txt}, env.txt)
- docs/agents/discuss/2026-10-24_2356_placement-hull-gates-g3.md
