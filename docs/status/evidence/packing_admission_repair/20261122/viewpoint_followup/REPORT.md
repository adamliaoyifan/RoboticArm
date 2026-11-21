# Five-intent full-aperture viewpoint diagnosis

Generation3, original eight-hour deadline unchanged. No runtime source changes,
native requests, map acquisitions, admission calls, simulator, actions or score.
The prior goal turn made progress through committed seed repair and measured
foreground attribution; this generation changes the next decision with a
bounded camera-origin comparison.

## Inputs and qualification

`camera_origins.json` binds exact G11 CameraInfo, request seed, expanded robot
model, public scene priors and calibrated scene configuration. Current scene
and robot mesh bytes match G11's frozen identities. Baseline intent matches the
archived camera target to the declared1e-9m/rad threshold. Previous analytic
segment/triangle controls pass. No simulator entity/physics geometry, box
catalogue or future sequence is read.

The floor domain is the frozen ix/iy stride5 active lowest-voxel-centre grid:
240 points. It is not the original7425-column denominator, continuous capacity
or observed free space. The453-unknown witness is separately retained and does
not rank candidates. Candidate-specific FK moves all own-robot mesh occluders;
two public static boxes remain fixed. Camera/LiDAR housing primitives are
explicitly omitted from this visibility model, not from native safety checks.

## Fixed results

Each intent ran one pure seed refinement. All intents fit the four opening
corners in the calibrated image. Ray counts below also apply actual configured
depth-Z bounds and the own-mesh/public-box occlusion model.

| Intent | Outward standoff m | IK | Predicted visible floor /240 | Witness /453 |
|---|---:|---|---:|---:|
| baseline | 1.272206 | converged | 125 | 199 |
| horizontal plus quarter width | 1.387242 | not converged | not_evaluated | not_evaluated |
| horizontal minus quarter width | 1.387242 | converged | 71 | 196 |
| vertical plus quarter height | 1.363589 | not converged | not_evaluated | not_evaluated |
| vertical minus quarter height | 1.363589 | converged | 12 | 31 |

The two nonconverged samples ended at reported position residuals8.443mm and
12.581mm. One seed/refinement does not prove unreachability or that another
physical IK branch cannot work. The converged opposite offsets made the chosen
visibility metric worse. This finite five-intent domain has no improvement
witness; it does not prove global optimality of the baseline.

Full-opening framing increases the standoff for the tested offsets. This
identifies a constraint worth separating from useful floor visibility; it is
not a proof that framing alone caused native IK failure. No uncertainty is
converted into free space or a reachability hard gate.

## Native decision and resource record

`matrix_freeze.json` freezes the five-cell results and ranking before any
possible native request. All alternatives are either unrefined or lower ranked
than the baseline, so no new native request was spent:0/3 allowance. The prior
qualified route is historical mechanism evidence, not a byte-identical path
certificate for every newly recomputed float-valued endpoint. No new native
route outcome is claimed.

The single static command completed in13.73s wall time with child maxRSS454864KiB;
exact streams and program copy are preserved. This is not a measured live view
or whole-cycle latency. A mistyped claim filename was rejected before task
execution; the actual helper-returned thread was then claimed. No product
sample or map budget was consumed.

## Next decision

Retain the current whole-opening policy until a separately bounded local-framing
comparison qualifies a different intent. Compare closer origins with a floor-
biased aim, keeping explicit image coverage loss, own/static occlusion, seed
legality and full-arm guard separate. Do not add hidden seeds, actions or a
driver fallback to make this matrix appear successful. A runtime change needs
evidence-supported selection ownership and focused behavior tests. The original
floor-source missing inputs, product cycle and capacity gates remain open.
