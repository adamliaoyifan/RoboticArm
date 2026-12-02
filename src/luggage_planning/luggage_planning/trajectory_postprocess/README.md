# Experimental bounded trajectory postprocessing

The production default remains `off`. Launch parameters
`trajectory_postprocess_backend` (carry) and `observation_postprocess_backend`
(post-release views) accept `off`, `ompl_totg`, `drake`, `trajopt`. The initial
placement policy and geometric search are unchanged. There is no optimizer
cascade. An optimizer failure preserves a certified incumbent only while its
input is still current. The complete performance and live gates are required
before selecting a new production default.

Carry optimization runs after original whole-chain certification and before
latest-map finalization. Connection results retain the original serialized
per-span constraints and exact ordered endpoints. The selected preparation
result carries these internal references; the public plan wire is unchanged.
Missing historical-cache provenance skips optimization. Aperture span
boundaries are exact joint anchors, not wrapped joint equivalents.

Post-release observation optimization first validates the original empty-tool
view, then shares a five-second budget per operation ID, two seconds per view
with one second for generation. Its exact original or improved validation pair
is passed to the existing executor, which still checks wire identity, empty
tool, fresh source, measured starting joints and terminal motion ownership.
A scene refresh discards the saved pair. Top-fresh early completion runs before
view generation, so an accepted fresh top causes no optimizer call.

Native modes are 0 (OMPL reduceVertices + TOTG), 1 (TOTG on TrajOpt geometry),
2 (retain Drake timed spline samples, check/dilate controller derivatives).
Mode 0 is the backward-compatible default when absent in config. The parent
kills a compute-only process at its deadline; the optional Python optimizer
execs the native worker in the same PID. No execution or controller client is
available to that worker. Inputs, stderr, output and intermediate optimized
trajectory are recorded through the existing evidence recorder.

Drake 1.51.1 uses warm-started quintic B-spline KTO, joint/derivative bounds,
exact anchors and frozen-scene collocation. Collision gradients currently use
finite differences through Tesseract. TrajOpt uses Tesseract 0.5.1's supported
planner interface, fixed anchors, free interior joints, smoothness terms and
collision terms; original path-region constraints are checked by the native
postprocessor, not included as TrajOpt optimization costs. Neither proposal
collision check is execution authority. Full controller-interpolant native
certification remains mandatory after native retiming/checking.

The scene bridge keeps concave triangle meshes (`tesseract_version=2`) and the
frozen ACM/payload/touch links. Unsupported geometry/frame semantics reject an
attempt instead of inventing missing scenes. Current Drake discrete collision
collocation and TrajOpt timestep checks do not establish continuous validity.
All paths require independent production certification. Drake/Tesseract are
optional runtime dependencies, not required to build or run `off`/`ompl_totg`.
The current adapters are deterministic except OMPL's configured random seed;
repeating Drake/TrajOpt with another experiment seed does not imply an
independent randomized solve.

The complete-route 50,000 sample resource cap counts unique native timestamps,
including every original knot. Shared interval endpoints are not charged twice;
the 10 ms interpolation bound is unchanged. Carry traces retain the specific
certifier refusal reason, including refusals before any RPC. Each cold native
worker sets its OMPL seed before constructing state-space/search objects.

## Offline budget and geometry experiments


Execution authority remains with the original complete native validator. Workers only propose trajectories against frozen inputs. Runtime defaults remain optimizer off, generation cap10seconds, Bullet collision manager and exact robot meshes.

Offline experiments may explicitly choose generation_cap_s up to600seconds, contact_manager bullet/fcl and robot_mesh_policy exact/convex. The latter converts only original robot meshes to individual convex hulls, preserving world/ULD and attached geometry. It is a conservative proposal approximation, can exclude feasible paths, and is not an execution collision-model replacement. All final curves are certified against the unchanged original scene, limits and controller interpolation. Per-object hulls must not be applied globally to the concave ULD.

FCL/Bullet penetration distances may differ. SceneState owners must remain alive while SWIG map references are passed to collision managers. Parent deadlines include serialization, imports, scene conversion, solve and native postchecking; no fallback creates a fresh allowance.

postprocess_budget_sweep.py separately measures feasibility certification and net-cost adoption. Expensive proposals are still checked in research, but this does not change runtime policy. optimizer_progress.jsonl preserves stage/config identity on failure and deadline. Every new experiment freezes its own installed artifact.

Experimental derivative_mode=contact_jacobian uses the closest contact normal and point Jacobians for the distance row, while path-region constraints retain exact-FK finite differences. This removes12 redundant collision queries per gradient. It is a subgradient at feature switches, not proof of differentiability or feasibility; final certification remains unchanged. Default is finite_difference.

FCL mesh-scene proposals now refuse explicitly: the installed0.5.1 concave-wall negative control returned an invalid positive contact distance. FCL remains available only for mesh-free or robot-convex-only primitive environments; this is not a production recommendation. Contact-Jacobian mode is qualified only for Bullet; FCL gradient controls were not numerically consistent at the declared tolerance. Historical failed controls and interrupted FCL matrix are retained.


`OptimizerSettings` exposes bounded research controls without changing execution defaults:
Drake minimum initial samples3–65 and major iterations1–2000; TrajOpt discrete
or cast-continuous collision costs/constraints; optional exact anchor projection.
A two-knot quintic seed with only3 initial samples can make the derivative-control-
point velocity bounds infeasible under the original duration cap. More controls
provide freedom; they do not relax velocity, acceleration or endpoint conditions.
Cast-continuous checking approximates moving links between knots and is guidance,
not proof of the actual joint interpolant. Native checks remain mandatory.
Anchor projection records the solver residual and restores exact original joint
coordinates before every resulting edge is rechecked; it never grants tolerance
at execution anchors. All research settings are recorded in stage evidence.

Research may retain named original robot link meshes while convexifying the rest.
Unknown link names reject the request. This explicitly recorded model choice is
motivated by a required endpoint excluded by link2's convex hull; it does not
change final collision geometry or license scene-dependent safety exceptions.

Optional Drake refinement checks a bounded, denser parameter grid after a solver
success, adds up to4 violated points per span, and warm-starts the same problem
within the original process deadline. Exhaustion or no new constraint rejects the
candidate. An optional nonnegative collision clearance is stricter proposal
conditioning only. The grid is not a continuous or controller certificate; the
unchanged native checks remain mandatory. Defaults retain0 refinement rounds and
0 additional clearance. Larger iteration counts and refinement can increase
compute cost without improving feasible motion; report failures in all timing.

TrajOpt `discrete_continuous` uses interpolated joint states between waypoints,
with an explicit longest-valid segment length. It avoids treating each robot
link's endpoint rigid-body sweep as the actual articulated motion. A sampled
joint path is still not an execution certificate. `cast_continuous` remains a
separate research option: swept-volume contacts may be conservative when both
payload and robot links move. No contact pair is excluded to obtain a solution.

`drake_solver` selects SNOPT(default) or IPOPT as a separate experiment, not an
automatic fallback. IPOPT uses limited-memory Hessian approximation and bounded
iterations against the same B-spline program, oracle, deadline and native final
checker. Solver convergence alone never makes a proposal executable. The native
negative control includes a collision that finite spline refinement misses.

Optional `decomposition_manifest` imports offline convex parts for robot proposal
geometry only. The manifest binds each link/collision index to the SHA256 of its
original mesh and every PLY part; paths must stay inside the manifest directory.
Collision origins and mesh scales are preserved. World and attached geometry
are not replaced. Exact-link overrides conflict explicitly with decomposition.
The parent records the manifest and unique asset bytes, including bad-hash input,
before launching optimization. Limits are 32 source meshes, 512 parts, 64 MiB
total part bytes, and 1 MiB manifest bytes. No decomposition library is required
at runtime. Approximate parts do not prove conservative containment: output must
pass the original native scene validator. Default is disabled; Bullet only.

`drake_total_iterations` independently controls SNOPT's `Iterations limit`;
zero retains the installed solver default. This is distinct from its major
iteration limit and the parent wall deadline. Explicit values are bounded at
1,000,000; IPOPT keeps its existing max_iter control. INFO31 (total iterations)
must not be reported as major-iteration exhaustion or a wall timeout.

The parent copies the verified, recorded decomposition bytes into its private
request directory and passes that snapshot to the child. Later edits of the
external asset directory cannot change the worker's proposal geometry. The
original descriptor/settings are retained as provenance; native final geometry
is still the unchanged original scene.
