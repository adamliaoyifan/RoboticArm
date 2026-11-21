# Plan-only whole-arm guard comparison

The completed pure-IK matrix found an alternative physical branch from the
actual archived pickup seed: same camera target, zero robot-occluded centres,
versus 202 for the refined historical branch. This is not yet a usable motion.

Next bounded test uses the installed native snapshot connector only. No Gazebo,
controller, vacuum, scene mutation, map acquisition, admission predicate or
scored case is called. The node owns a private full PlanningScene. Preserve the
exact archived before-view scene plus the original MoveGroup's unknown-hull
guard additions, path constraints, URDF and SRDF. Input mesh bytes must retain
the old evaluator identity; native executable and loaded libraries are captured
as the current engineering implementation, not relabelled as G11.

Four cells, once each, no retries: (1) archived start=goal healthy control,
budget 2 s; (2) same state with an explicit 20 cm box centred at the robot TCP,
budget 2 s, must reject STATE_COLLISION; (3) archived start to historical
commanded view target, budget 10 s; (4) archived start to the zero-occlusion
offline IK result, normalized only to an equivalent limit-legal winding near
the same start, budget 10 s. Whole-case command timeout 90 s including up to
20 s discovery and teardown. At most four service requests, two owned processes,
2 GiB combined RSS target; these are planning requests, zero map acquisitions.

Qualification requires healthy=true and negative=false with explicit collision
reason. Each comparison retains success/complete/reason, checked states,
initialization/endpoint/direct/planner/output timing, full request/response CDR,
FK/limit equivalence and returned path. A timeout is not an unreachable proof.
Even a valid native path does not certify the historical MoveGroup pipeline or
remove foreground environmental occlusion; this test only determines whether
the own-robot visibility alternative survives the actual full-arm guard model.
