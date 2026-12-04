# 2026-11-15 -- Atlas plan readiness and packing spacing

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only user follow-up, goal stays paused. Atlas contribution/cache evaluation
has detailed design ATLAS_ROUTE_TOLERANCE_EVALUATION_20261113.md, explicit
dispatch_ready:no. Paired onlineIK/Atlas/current ordering,16strata,3seeds and
cache controls specified; native replay harness/qualified coverage/concrete
independent evaluator/frozen execution revision not ready. Corpus has4qualified
cases/2of16strata, no native benefit campaign. Runtime identity qualification
is distinct from comparative Atlas acceptance.

MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md ST6 has conditional domain and
deep fallback outline but not decision-complete deep-then-stack-before-outward
policy. Current solver key prioritizes lower support layer then greater depth;
explicit third-box stack task in baseline does not implement automatic deep
stacking strategy. Need define depth-front equivalence, height/support ordering,
route fallback and resumable candidates plus actual packing/route metrics before
dispatch, without guessing new cutoff constants.

Shared production placement_query nominal side gap0 permits final contact;
current full-model operation launch uses2cm per-side XY occupancy expansion,
vertical extra0. These are distinct. Legacy low-level solver retains5cm default
without explicit params; shared entry overrides it. Do not claim every alternate
launch/direct consumer has been cleaned. Latest successful floor boxes world
collision-AABB projected gap is0.06655594m (lower bound on true separation),
so no evidence of compact/face-contact packing or before-after gap improvement.
Not all6.7cm can be attributed to2cm expansion: ranking, discrete candidates,
retention and actual route rejection need separate review. No behaviour changes.

## Pointers

- docs/plans/ATLAS_ROUTE_TOLERANCE_EVALUATION_20261113.md
- docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md
- docs/status/evidence/loading_tolerance_go/20261114/operation_corpus/REPORT.md
- src/luggage_packing/luggage_packing/placement_query.py
- src/luggage_packing/luggage_packing/placement_solver.py
- src/luggage_gazebo/luggage_gazebo/operation_launch.py
- docs/status/evidence/loading_tolerance_go/20261115/o_rgbd_checkpoint_01/spacing_review.json
