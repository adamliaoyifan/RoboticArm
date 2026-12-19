# Verify G7 and PR-B placement together

Set absolute paths for the primary workspace P, the pinned PR-B evidence E,
and the built trees I (AB), GG (G), T and U (C3). From the built D1 tree run
`OUT=/absolute/fresh/path bash scripts/g10_planes/integration/D1/verify.sh`.
Use the plan's Humble environment on an idle Orin. The original four-pose
environment selects system SciPy for R1948. Keep ROS domains 169 and 175
free for the full run.

The driver checks the 950 original IDs, two native trajectories, the directed
geometry matrix and rollback. It then measures one warmup and five alternating
pairs. Native samples compare independent search counts and settled poses.
C3 only enumerates upright windows. G also publishes them. T and D1 build the
full directed catalogs. The RPC workload uses the isolated F06F sensor fixture
with the real planning stack. It cannot qualify archived motion.

For paired automatic RPC solver time, exclude the side catalog interval
from D1 because T builds it after stopping the search timer. Also compare
the full service time and enforce the 30 s deadline including catalog work
on D1. The D1 catalog timer stops after publishing a readable pending summary.
T's historical catalog timer counts component work only. Use the separate
cold catalog runs for a common readiness boundary.

Read the per-run lookup measurements and absolute-limit flag for the T
baseline. The reference routinely exceeds 250 ms. Only the pinned T
measurement process runs with D1_MEASURE_BASELINE=1 so all samples survive.
The candidate must meet the original cap on every lookup. The additional
D1 stale capture control reuses an observation under a new ID. This request
was accepted before the single-use check. It has no comparable T rejection.

Use CPUs 4 through 7 for both F06F process trees on this Orin. They share
a frequency policy. Timestamp completion via the ROS future callback to
avoid rounding the shortest duplicate refusal to a 5 ms polling interval.
For automatic branches the input workload includes the ordered direction,
rank and key of every attempted target. Keep the native outcomes of each
direction in cases.jsonl under native/preparation. Replay both policies on
the same successful paths and first refusals as described in rpc/README.md.
