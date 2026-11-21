# G11 observation discussion: independent corrections

This is a read-only review of the preserved G11 case, not another acceptance run. Product revision2ec2adb9, review HEAD597703f1; no product/config/install/threshold/contract change, simulator, native RPC or scoring. Original Claude DISCUSSION_SUMMARY.md, REPORT.md and verdicts remain unchanged. audit.py reads original CDRs and six SQLite bags with mode=ro; commands.json, inputs.json and audit_page_check.log bind the result.

## Findings supported by original bytes

| Claim | Direct check | Decision |
|---|---|---|
|352 branches,640 outside+64 unknown |Prepare response contains352 uniquely identified bound_placement_admission rows:320 outside_hull+32 volume_unknown |Use352 branches and320/32 branch reasons.640/64 double-counts the event population; no explanation based on704 distinct failures |
|Only11 positions sampled |candidate_accounting:22 poses,11 positions,352 refused branches; no local/connection request boundary |Confirmed for this retained/enumerated pool, not proof of exhaustion of all legal observed space |
|Actual envelope dimensions unavailable |All352 admission rows carry admission_inputs: attachment/conservative geometry, release rotation/translation, solver parameters and map/snapshot identity |Exact replay inputs exist. First nominal dimensions .496238/.367377/.247150; conservative .470244/.592842/.306757, with explicit axis transforms. Do not compare axes or infer shrinkage without those transforms |
|Figure demonstrates actual envelope collisions |figure_g11_admission.py and figure_g11_3d.py instead use nominal .48/.60 and invented .03 margins |Figures are approximate illustrations, not measured envelope witnesses or justification for shrinking safety margins |
|D555 zero keys because LiDAR visited the cells before |beginFrame resets frame_visits_ on each collect; FirstActive is within the acquisition, not across time/sensors. receipt.free_keys=scan.free_cells.size() before map application |Claim is false. free_keys is per-acquisition distinct active free keys, excluding same-acquisition hit keys; changed_keys tracks actual probability mutations separately |
|D555 keys always zero |Retained sensor-window bags:618 INTEGRATED D555 receipts,608 zero-free and10 positive-free;607 Livox receipts include483 INTEGRATED, all positive-free |Not always zero. Positive example D555 stamp19.075s free_keys3. Most zeros still need frame→TF→active-domain analysis; no new fault attribution from these counters alone |
|11,520=6,250 valid+353 self+5,270 misses |Original raw frame:6,250 finite+5,270 nonfinite=11,520. At nearby stationary stamps .6/.7/.8s mask reports353 robot_removed,5,270 clipped |Finite includes the robot points; quoted three-way sum is11,873. If same-frame counts are proven, retained finite output is5,897. Do not mix stages or use count equality alone as a ray identity join |
|80% free means sufficient usable placement area |Nine original ReadCells response pages byte-match the supplied z/y/x map. Active cells:427,933 free,104,638 unknown,1,129 occupied;15,750 inactive |80.1823% active 3-D cells free, not80% legal placement centers.2,404 columns have all active cells free; renderer's all-z test counts1,885 by also requiring inactive cells to be free |

The original G11 Prepare still returns SEARCH_INCOMPLETE. The gate refused all generated bound proposals. Whether every rejection is geometrically faithful can be independently replayed using the saved transforms. Whether another unsampled admissible pose exists is not evaluated by this review. Calling the container physically insufficient, or calling every remaining issue a real-space limitation, exceeds the evidence.

## No-return proposal: narrower valid scope

The cloud pipeline currently admits measured finite nonzero XYZ. Self masking discards INSIDE and non-OUTSIDE labels, compacts the cloud, and does not replace discarded hits with infinity. The observer subsequently filters nonfinite XYZ before constructing rays. Consequently castFreeRay is not the first location that loses these nonfinite samples; changing that kernel alone cannot recover scan direction or return meaning after compaction.

The reviewed raw frame's5,270 nonfinite coordinates establish missing finite endpoints. They do not by themselves establish transmitted beam direction, a valid maximum-range no-return status, an unoccluded path or an admissible40m free prefix. Generic NaN/Inf must remain distinct from self/payload-masked returns, acquisition/transport errors and true maximum-range misses. Never clear behind the robot, payload or first return. Any additional ray representation must preserve acquisition-time frame, pose, beam validity, range, mask occlusion, configuration identity and actual ingress/receipt lineage. Synthetic directions based on the simulator raster must not silently become a hardware assumption.

The official MID-360 specification gives40m at10% reflectivity and70m at80%, and does not guarantee close low-reflectivity/thin targets. The sim's .1–40m raster cap is not identical to an unconditional real-sensor certified-free range. Source: https://www.livoxtech.com/mid-360/specs . Whether a qualified simulator-specific scan message supplies reliable max-range misses remains open; no such contract was proved here. A ratio of discarded points cannot predict a ratio of additional usable volume.

## Correct next sequence

1. Reuse the same G11 snapshot and saved352 bound-envelope inputs to reproduce320/32. Compare exact legal-center coverage across the observed domain, including inward neighbors of the11 sampled positions, without changing margins, support, release gap or unknown semantics. Establish whether admissible poses exist outside the retained pool before editing search. Report candidate, binding and predicate counts separately; a replay failure or missing input is not_evaluated.
2. If exact gates find legal unoffered positions, repair generation/retention at its owning boundary. Prefer generating within the free-volume center domain for the actual bound envelope (geometric erosion), or rejection-guided inward continuation, rather than shrinking the envelope. Bound generation work and preserve bottom/depth/region fairness and original deadlines. Regression must include nominal-fitting but envelope-invalid wall poses, an interior legal successor, and all-invalid/unknown cases.
3. Evaluate the no-return optimization separately. First prove source-specific beam/range/status semantics and carry them through self/payload occlusion filtering. Controls: real finite hit, certified max-range miss, NaN/Inf of unknown cause, self hit, payload hit, sensor gap, missing TF, range limit, and no clearing behind an obstacle. Until then generic invalid points produce no miss update. No sim-only assumption may enter the real O adapter.
4. Prefer measured coverage for the envelope/swept region that actually blocks a candidate when selecting among already authorized views. Do not infer that changing a view or adding a new action is automatically authorized. Global free percentage is diagnostic, not the optimization target. Deployment structure authority remains missing; no prior exemption or simulator mesh as online truth.
5. Only after qualified behavior changes and rebuild/install checks freeze a new read-only acceptance generation. G11 direct connection remains live not_evaluated, with its original22 archived deadlines and two unreproduced old successes. A new case may fail at any stage; infrastructure is not proven globally defect-free by earlier finite gate passes.

## Case→cause→prevention

| Case | Common cause | Existing boundary to enforce |
|---|---|---|
|640/64 vs352 |Mixed event/branch denominators |Compute from uniquely identified admission rows; audit.py asserts identity cardinality and balanced reasons |
|FirstActive misread |Local scratch lifetime inferred as global map lifetime |Trace producer, reset scope, receipt assignment and mutation consumer; preserve positive repeated-frame witnesses |
|Nonfinite promoted to free evidence |Absence of an endpoint treated as a measured empty ray |Require source-specific validity and occlusion semantics before miss updates; no unknown→free shortcut |
|Approximate envelope figure |Available primary geometry replaced with nominal dimensions |Use saved admission_inputs and original transforms, label approximation and separate illustration from proof |
|Rejected pool described as full scene |Sample exhaustion confused with feasibility proof |Compare generated centers with exact legal-center domain and retain unattempted work separately |

Remaining not_evaluated: full exact spatial admission replay, individual optical zero-frame ray replay, qualified no-return semantics and map effect, direct-connection live behavior, full Prepare/cycles/original3, mixed capacity and authoritative deployment structure geometry. No new scored run or product repair is claimed in this review.
