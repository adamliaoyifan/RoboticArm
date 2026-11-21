# G10 measured local-check bottleneck and exact obstacle-union repair

Tested source `825cc8fb084d894d113c5e13028c0895206e36f9`; task G10-LOCAL generation1, eng/codex/gpt-6, started11:42:58+08. Baseline3ae61fd8 and unrelated dirty bytes preserved. Input: G9 observed-only coverage1 complete failed-stage evidence, exact16 local request/response CDR pairs and full observed snapshot. No Gazebo, controller, physical box or scored case was started. All26 isolated native calls ran once per named condition on domain177, within64-call/1200s/8GiB diagnostic allowance, with owned-process cleanup.

## Corrected causal finding

G9 genuinely exhausted the2s local budget:15 DEADLINE and1 completed NO_PLACE. The stronger claim that construction alone consumed the budget is contradicted by **all16 recorded diagnostics**:272–448 IK attempts and893–1364 collision checks, including placement work. DEADLINE never meant unreachable or unattempted checking.

Actual original executable matches G9 frozen identity. Unmodified replay of first request again DEADLINE, completed-refusal control again NO_PLACE. Added native timers (no IDL/protocol/budget change) on the same first request measure initialization0.03035s, pickup search1.00331s, placement search0.96642s, collision calls1.94884s. IK inclusive0.66703s overlaps collision callbacks; do not add them. The callback's first cold response2.30974s additionally includes pre-checker initialization outside its clock; the original G9 warm responses were~2.01s. These are instrumented finite observations, not exclusive totals or a hard-response-latency guarantee.

A **diagnostic-only10s allowance** on the same raw request completes LOCAL_PATHS_VALID in2.35037s, two branches per endpoint, collision2.28692s. Production2s is unchanged. The evidence supports repeated full-scene collision work dominating this measured request, not a broken solver, construction-only stall, or proof of irreachability.

## Representation repair and actual producer proof

`placement_prior.volume.blocked_volume_runs` first forms identical old vertical intervals, then partitions neighboring XY intervals with the same integer Z endpoints into rectangles. It never fills a free/inactive hole, bridges a free Z interval, changes ceiling clipping, or mixes different collision policies. Existing XY/Z margins apply once in the shared private-scene producer; dilation distributes over the unchanged box union. No LOD, decimation, crop, new prior, margin reduction, scene cache, budget scaling or retry was added.

Reconstructed the complete **actual** G9 map through production assemble_snapshot with admitted original pages: epoch1/rev36/obs484,75×99×74. Original5381 generated voxels match serialized request geometry to2.22e-16m. New2220 prisms cover exactly all96489 blocked active cells, with no overlap or missing cells (integer full-grid equality). World objects5384→2223. Static objects, meshes, octomap, robot state, ACM and every non-world field remain equal. Frame transform is recovered from and cross-checked against every original serialized object; it is evidence-only, never a new deployment constant. See scene_comparison.json and compose_scene.py.

## Native behavior controls

- Original checker2s first request: DEADLINE; completed-refusal control remains NO_PLACE.
- Timed checker original2s/10s and refusal2s: separated initialization/search/IK/collision costs as above. Increasing10s was an experiment, not production policy.
- Exact producer's merged voxel objects substituted into each of16 original queries, preserving their other fields and2s budget: **16/16 complete,12 LOCAL_PATHS_VALID,4 NO_PLACE,0 DEADLINE**, elapsed0.372–0.902s. Explicit0.6m pickup-entry obstacle negative: complete NO_PICK,0.850s. Each condition once; no reliability estimate or universal speed guarantee.
- Independent installed ValidateRouteV2: the first merged witness's identical216 dense states across pickup/contact/departure and placement/departure validate against the **original full scene** with proper world/attached payload phases and original pickup-departure support contract. Same states validate under merged geometry. An explicit pickup blocker rejects at sample0 under **both** original and merged scenes. Four actual service calls, result0 with expected all_valid true/true/false/false. No fake all-reject success.
- Final checker binary equals profiled/merged native executable by hash; independent validator equals G9 frozen and final binary. Original baseline checker matches G9 frozen binary. Kinematics config matches historical frozen bytes; full archived URDF/SRDF and complete request scenes preserved. identity_binding.json records26 calls and identities.

## Verification and prevention

Final production build01:15 packages, exit0, no concurrent changes. Installed suite **563 passed,0 fail/error/skip**,27.46s; one optional historical transport fixture explicitly deselected/not_evaluated. Install checks **286/286**, with shared volume/snapshot imports now explicitly covered. Source focused257 pass. Actual commands and all failures remain under this evidence root.

New behavioral tests cover24 deterministic random mixed occupied/unknown/free/inactive masks, nonrectangular holes, vertical gaps, partial ceiling, deterministic partition, no mutation, actual transformed private scene, unchanged per-axis inflation and independent inflated-union oracles. Existing map provenance, runtime constraint reuse, scenes/endpoints and startup/capture suites pass. Native initialization/pick/place/IK/collision counters remain available in every completed check's existing diagnostics_json; no ROS IDL added. Closest normative placement_prior.md documents exact union partition and overlapping timer interpretation.

Failed development checks are preserved: first test used byte equality of nondeterministic CDR alignment padding; corrected to every ROS message field. Two test collection attempts lacked the existing perception fixture path; corrected installed-mode test environment. No scored/live retry was used for either. All native responses, request identities, command outputs and process exits remain available.

## Secondary effects and limits

The shared converter is consumed by Prepare, runtime revalidation, view planning and standalone context, so no separate preparation/execution geometry implementation is introduced. Owner map, measured support, placement ranking, contact dimensions, masks and sensor provenance are unchanged. Generated IDs index emitted prisms, not individual columns; larger-prism contact diagnostics require the bound map+transform and serialized bounds rather than old index arithmetic. Scene/proposal hashes change naturally; old collision verdicts are not reused. Worst-case checkerboard/no matching Z intervals yields no reduction; existing8M-cell contract and20000 pre-merge run cap remain, with bounded additional sorting/storage. This is deterministic compression, not a minimum-box solver.

Fewer objects may also reduce downstream copy/serialization and connection/certification cost, but those benefits are not measured here. Different native branch outcomes under time-bounded search do not imply changed reachability. Whole Prepare, carry/execution, current-map updates, single-box cycle, original3 and mixed capacity remain **not_evaluated** by engineering. Independent full-arm path proof is finite, not whole-cycle admission or a population reliability claim.

G9 LiDAR acquisition lineage PASS and3121 measured fully-free columns remain valid observations. The comparison to g6's1956 columns is across different runs/capture histories; it does not alone isolate the sensor's causal marginal gain or establish improved planning reliability. Historical g4–g9 verdicts/contracts remain unchanged. Deployment structure geometry remains an independent missing authority. A new read-only EVAL g10 must retain rehearsal→coverage1→conditional original3 and complete timing/capture gates.

## Dispatch input check

The inherited commands.freeze_check pointed to nonexistent freeze/protected.sha256 although the actual protected list is at the evidence root. G10 corrects its argv to the root list and executes that exact CLI before dispatch. Historical G9 contract is untouched. This is a dispatch-artifact path correction, not a product change. Diagnostic replay archive preserves raw controls and source/binary baseline; the manifest indexes original files and archive.
