# G6 LiDAR counterfactual claim review

## Decision

The existing RGB-D + LiDAR input is a reasonable experiment, not an established solution. Do not use the reported 98% projection as evidence of planning coverage or predict a lighter native scene from it. No product bytes, policies or old verdicts changed; no simulation was launched. Base revision and dirty state are preserved in revision.json/status.z.

## Reproduction

Run from the workspace root:

```sh
scripts/production/run.sh python3 docs/status/evidence/g6_lidar_feasibility_review/20261120/audit_claims.py
```

The audit consumes the archived g6 immutable ReadCells pages, verifies page identity and dimensions, and reclassifies the original mid360_sim_free.npy mask. audit.json binds consumed CDR/model/config/script bytes and native request/response identities. These are arithmetic rechecks of the SAME idealized mask, not a new sensor simulation, a native path replay, or bounds on real LiDAR capability. The bag is read-only; it contains JointState but no raw or filtered LiDAR topic. Native CDR decoding is offline, with zero new service calls.

## Observations and source-established mechanisms

| Item | Verified result | Meaning |
|---|---|---|
| Original 98% expression | 7279/7425 columns | Uses any simulated free voxel along Z to certify a whole column; invalid for complete-column free coverage |
| Original archived baseline | 1956 columns | Requires every cell, including inactive hull cells, to equal free; wrongly excludes 478 additional fully-free active columns |
| Correct all-active-free baseline | 2434/7425 | Excludes inactive cells without declaring them free |
| Same idealized mask, all-active-free union | 2437/7425 | Only 3 additional complete free columns in this mask; partial free volume can still help a local trajectory, so this does not prove LiDAR ineffective |
| Archived active volume | 533700 cells: 414361 free, 118223 unknown, 1116 occupied | Free 77.64%, unknown 22.15%; “97% unobservable space” does not describe this volume or the complete-column metric |
| Idealized additional free cells | 8051 | Treats only unknown cells hit by the synthetic ray mask as free; occupied cells stay blocked |
| Native vertical blocked runs | 5083 before; 12068 after the same mask | Current converter merges consecutive Z runs only; sparse clearing fragments tall unknown columns and can INCREASE object count |
| Actual archived native inputs | 14 requests, each 5086 world objects, of which 5083 O voxel objects; budget_s=2.0 | Establishes actual consumer load and configured per-request allowance |
| Actual native outputs | 11 DEADLINE, 3 NO_PLACE_LOCAL_BRANCH; sum server elapsed 27.839s | Confirms signatures; neither heavy-scene causal attribution nor physical impossibility follows without a matched control |
| Synthetic pose selection | 38/40 pass current joint stability gate at their JointState timestamps | Two pose samples are ineligible; this is not proof of actual scan callback admission |
| Sensor/model discrepancy | Simulated rays use mid360_mount_frame; livox_frame is displaced +0.047m in its parent | Acquisition origin differs by more than two grid cells; use optical origin for a qualified replay |
| Scan discrepancy | Counterfactual 240x22 directions; archived simulator 360x32 | Sampling differs; actual finite endpoints, self mask and scene occlusion were not replayed |

Unknown and occupied both block online planning; “unknown” means not yet established, not inherently unobservable. A 2-D footprint projection cannot certify the 3-D swept volume. NO_PLACE_LOCAL_BRANCH means this bounded search found no branch in its current scene; it does not prove the physical arm cannot fit, especially when unknown geometry participates.

The source trace is operation_launch.operation_o_sources -> selected_map_nodes -> observer LiDAR subscription -> native snapshot -> blocked_volume_runs -> CheckGraspLocalPaths. integrated_sensors is a derived launch-manifest field, not a user configuration knob. The supported input is --observation-sources rgbd_lidar (resolved operation_o_sources=rgbd_lidar). Existing stationary XYZ admission and acquisition-time TF/self-mask checks must remain; no moving-scan integration without appropriate deskew evidence.

## Capture and causal limits

G6 canonical failure_window.json PASS does not establish complete run-level evidence. Its driver manifest still records capture_complete=false with failure_post_window_incomplete and observer_window_dropped_records. The reference auditor consequently cannot apply its strict pre-execution exemption; a raw last_contacts identity failure is independent. Retain all verdicts. Before another scored campaign, diagnose these actual consumer disagreements and preserve LiDAR raw/settled/masked inputs; the g6 bag cannot be used to prove their absence means no physical rays existed.

The 11 deadlines are consistent with heavy scenes but do not prove that mechanism. Compare fixed request/model/seed/budget with actual RGB-D versus fused maps, preserving actual object/run counts and IK/collision counters, scene construction, serialization, queue/wait, native service and total preparation intervals. More known space need not mean fewer collision objects or faster search.

## Next experiment sequence

1. Use the existing opt-in rgbd_lidar route, keeping initialization observed-only, both executed view targets, motion count, geometry/margins, sampling gates and preparation/native budgets fixed. Do not add full-scan motion or weaken unknown semantics in this experiment.
2. First qualify recording/readiness outside scoring: preserve raw /livox/lidar, stationary unmasked and self-masked output, lidar_status, self_mask_status, sensor-specific owner receipts, stamped TF/JointState and map identities. Require at least one traceable accepted, masked, sensor-origin LiDAR observation that changes in-domain evidence; missing samples are not_evaluated. Topic presence alone is insufficient. Recorder budgets/liveness must be qualified before a long run.
3. Inspect the real frozen pre-Prepare volume: count active voxel states, complete free columns with inactive cells excluded, vertical obstacle runs and actual native scene objects. Inspect the measured box envelope AND whole-arm corridor; do not use projected coverage as admission. Report changes without an invented 98% bar.
4. Profile bounded local checking on preserved requests before claiming the timeout mechanism or changing its budgets. A scene representation optimization must preserve blocked geometry and native collision verdicts; a performance change is a separate variable from sensor fusion.
5. Once capture and actual-consumer qualification pass, freeze a new read-only generation: coverage1 must complete one full cycle with applicable evidence, then fresh original3 must complete three. Any failed witness stops; no scored retries, density/capacity or reliability claims. Exact frozen commands and recording configuration are prerequisites to dispatch_ready, not implied by this review.

Deployment-authoritative structure geometry remains open. Its benefit is stable structural evidence; it is independent of whether the LiDAR experiment succeeds.

## Case / cause / prevention ledger

| Case | Demonstrated cause or gap | Prevention and limit |
|---|---|---|
| G4 declared empty vs new structure | Preparation and execution consume different spatial evidence | Preserve unknown/occupied and inspect preparation/execution map identities; not a proof that one view covers a route |
| G5 pickup-only view | No in-domain rays despite receipt activity | Validate real in-domain evidence at the owner, not topic or integration counts alone |
| G6 98% counterfactual | Any-height projection promoted to whole-column clearance, inactive cells counted as missing free | Preserve native cell semantics, quantify full 3-D/active-only coverage; test a ray through one height against a whole-column claim |
| G6 predicted scene speedup | Less unknown assumed to mean fewer collision objects | Count vertical run fragmentation and actual native objects before a matched timing experiment |
| G6 capture disagreement | Canonical window pass promoted to whole-run completeness | Audit each final consumer independently; retain map-ring drops, driver post-window and raw identity failures |

This ledger enforces existing measurement-before-inference and consumer-trace rules. A code change or new hardware success claim is not supported by this arithmetic audit alone.
