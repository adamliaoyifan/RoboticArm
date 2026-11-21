# Next bounded decision: camera origin versus pedestal occlusion

The seed repair is deliberately insufficient to claim complete observation:
the current intended camera origin still has 244/453 target centres behind the
archived public pedestal box. Do not spend another scored run to rediscover
this known visibility defect. The next independent engineering generation
should compare camera origins before changing startup behavior.

Use only calibrated opening corners, actual CameraInfo, the real robot model,
archived measured start, the consumer's public static collision priors and the
measured map. Keep the453-centre witness as an offline diagnostic workload,
never as a runtime fixture. Also score sampled floor-domain visibility to avoid
optimizing only one historical box. Neither metric is measured free space or
legal packing-centre capacity. Future box dimensions/sequence remain absent.

First matrix: the existing aperture intent and four intent offsets at plus/minus
one quarter of the calibrated aperture width/height along its two in-plane
axes. These fractions define a finite diagnostic domain, not production safety
parameters. For each, solve the outward standoff needed to fit all opening
corners with the actual intrinsic matrix, retain the exact camera intent,
refine once from the archived measured state, then evaluate pedestal/own-robot
occlusion. Do not use the old robot cloud as a static occluder after changing
joint configuration. Report all failures and no-solution cells; absence in
these five samples does not prove global infeasibility.

Before native requests, freeze exact target/seed/model/guard input and a small
new request allowance. Retain healthy and explicit collision controls, then
one request per selected candidate. A visibility-only winner must still pass
actual joint limits and the entire guarded robot route. If whole-opening FOV
fit forces all reachable origins behind the pedestal, assess partial-opening
coverage as a distinct view-intent decision, with explicit consumer semantics
and no automatic extra observation actions.

Only evidence-supported selection belongs in runtime. Prefer a narrow view
intent/seed module and existing planner gates, not another driver search loop.
Preserve one view action unless a new plan explicitly changes that contract;
all true map updates still require measured returns. This note is not a live
dispatch or a renewal of historical budgets. The original eight-hour deadline,
physical floor-input dependency and unpassed product gates remain.
