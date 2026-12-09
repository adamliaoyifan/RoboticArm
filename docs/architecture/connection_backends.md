# Connection backends and experimental reuse

The experimental V3 service `/joint_operation/plan_connection_v3` adds an
explicit owner/generation, frozen backend/process seed/direct policy, absolute
host monotonic deadline and terminal CLOSE. It does not replace the V2 service.
Only identical full scene bytes, model, snapshot identity, constraints and
validator profile can share compact proposal graphs. A changed context cannot
look up the previous context's graph. Closing clears all contexts; terminal
generations cannot be reopened or extended by another subquery.

Graph reuse imports only fully checked successful path vertices/edges through
OMPL LazyPRM's PlannerData constructor, which marks imported validity unknown.
The current full-scene checker and final dense output check remain mandatory.
Failed diagnostic traces and internal OMPL trees are not retained. Conservative
retained-byte charges include container/allocation overhead, with a hard
admission limit of at most 256 MiB. Query workspaces and process RSS are separate
metrics; this limit is not a process RSS guarantee. Resource exhaustion stops
expansion without declaring a connection infeasible. A checked path can still
be returned when its optional retention exceeds the resource allowance.

V3's optional aperture mixture samples 50% globally and 50% around bounded joint
hints. Hints grant no collision validity, plane order or crossing count; the
same full geometry and constraints apply to every sample and final path.
The sampler reports actual global/guided proposal counts. These mechanisms
require their own behavioral and real-workload qualification before promotion.

The native `snapshot_joint_path_node` retains its V2 wire contract and default
`connection_backend=legacy` MoveIt path. Read-only experiments may explicitly
select `rrt_connect`, `lazy_prm`, `eit_star`, or `eirm_star`; V2 constructs fresh
single-query OMPL planners. V3 optionally imports LazyPRM proposals within one
explicit request, under the context and revalidation rules above. They use
bounded raw joint coordinates, the current full-scene collision/constraint
checker, first-exact-solution termination and the same final dense path check.
No endpoint repair, angle wrapping, fallback planner or execution authorization
is introduced. The service-level legacy default is distinct from the production profile.
The current production profile explicitly selects EIT* V2; graph reuse remains
disabled. Backend experiments do not change placement or local contact paths.

`connection_direct_check` defaults to true and independently controls the
joint-space straight-line proposal. Explicit `connection_random_seed` is a
positive process seed, set before constructing any OMPL RNG; it does not reset
per query. An unspecified legacy seed retains the previous RNG behavior.
Diagnostics name backend, seed scope, direct/search/output timing and reuse.
The experimental state cap counts all validity calls. Legacy diagnostics have
`search_checked_states=null` because MoveIt internal calls were not counted;
do not compare these counters as if they covered the same work. Use the new
`rrt_connect` as the like-for-like search/checker ablation baseline and retain
legacy as the separate product baseline. A cap stop is incomplete search.

Run installed fixture controls with
`scripts/production/run.sh python3 scripts/production/connection_backend_controls.py
--evidence /absolute/fresh/directory --seeds 0 1 2 3 4 5 6 7 8 9`.
Each seed index maps to OMPL seed index+1 in a fresh native process. This uses
no Gazebo or controller, preserves failures and original CDR, and checks both
direct-check settings. Synthetic controls establish neither real-cell speedup
nor whole-operation success. Add `--suite v3` to exercise session lifetime,
invalidation, bounded graph retention and the sampling mixture. Real-workload
qualification and Thunder evaluation remain separate work; see
`docs/plans/TRAJECTORY_BACKEND_EXPERIMENTS_20261129.md`.

Observation postprocessing starts its generation window after initial freshness
validation. Freshness remains charged to the shared per-box allowance and caller
absolute deadline; final validation and net-cost adoption remain mandatory.
