# 2026-11-15 -- Mixed input scope and observed failure counts

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only follow-up; checkpoint goal remains paused, no sim or behaviour edits.
O mixed full-model01 returned3box functional pass but lacked positive LiDAR
integration witness; loaded diagnosis showed exact-TF arrival refusals. O02
after bounded wait has112positive Livox/55D555 in final window, firstbox
COMPLETE then box2 SEARCH_INCOMPLETE before grasp. Different revisions and
only1post-repair full mixed attempt cannot estimate population failure rate.
Latest G04 was explicitly rgbd, first COMPLETE then map acquisition-age refusal
before second Prepare RPC. No comparable G mixed three-box repeat campaign
exists in these reviewed records; do not label G failure mixed-fusion failure.

Current selected production composition supports either map owner using common
optical depth rays and masked LiDAR topics. Depth+intrinsics become PointCloud2;
LiDAR preprocessing/self-mask independently yields PointCloud2; each original
acquisition stamp/TF/ray origin is consumed by selected occupancy owner. This
is map-level measured occupancy integration, not raw image/LiDAR paired fusion
or automatic LiDAR refinement of box-size estimator. RGB for semantic/box
perception must be distinguished from depth-derived map rays.

Envelope overshoot is a shared perception/grasp/payload-envelope issue, not
established as O/G tree fault. Underestimated shape is consistent with evidence;
centre/orientation and envelope transformation contributions remain unseparated.
No real-error range inferred or thresholds modified.

## Pointers

- src/luggage_gazebo/luggage_gazebo/operation_launch.py
- src/luggage_gazebo/luggage_gazebo/operation_map_launch.py
- src/luggage_perception/scripts/observer_depth_node.py
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_full_model_01/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_full_model_02/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_full_model_04/REPORT.md

## Follow-up -- single-source and frequency

RGB-D-only O three-box already functionally qualified. LiDAR-only occupancy
is a possible source contract but no explicit lidar-only production selector
or whole-chain qualification currently exists; current pick perception still
requires RGB-D. Do not equate single-source mapping with sensor-free grasping.

Source depth adapter timer0.2s caps emitted depth rays at5Hz; both cloud adapters
require motion stability (default0.5s settling), so movement intentionally
interrupts admission. Post-repair mixed final11.1s window gives Livox10Hz and
D5554.90Hz valid integration; original-to-masked LiDAR also10Hz. RGB-D checkpoint
final13.794s window gives28valid receipts~1.96Hz,17positive cell updates; raw
images~15.15Hz. These finite final windows do not establish sustained rates.
No evidence that mixed box2 SEARCH_INCOMPLETE is caused by too-low sensor Hz.
Confirmed earlier mechanisms are TFarrivallag(~40ms versus50ms TF period)
and G cross-return age~51.5s versus1s freshness, distinct from raw sensor rate.
No code/simulation/resume; goal stays paused.

- docs/status/evidence/loading_tolerance_go/20261115/o_rgbd_checkpoint_01/input_frequency_review.json

## User correction -- native depth rate and static map persistence

User requires depth point clouds around15Hz; current hard0.2s adapter timer
violates that requirement. Source-derived defect, not inferred from sim failure.
Proposed correction is acquisition-pair driven generation at input cadence,
original stamps, single consumption, bounded work with explicit overload
diagnostics. Separate cloud production, TF/motion admission, fusion and content
change rates; a15Hz timer alone does not establish15Hz useful output. Existing
stationary admission currently also gates cloud production; moving-frame output
and occupancy admission must be separated explicitly in next implementation.

User confirms return to pickup must not by itself invalidate previously observed
ULD. Current GridGSnapshotPort acquisition age check and normative cargo_grid
contract enforce elapsed age after any measured update; this existing contract
needs explicit revision, not only increasing1s timeout or stamping old data now.
Preserve observed cells and original observation provenance while task stationary
premise/current epoch/config/validity remain; robot leaving field-of-view neither
turns known cells unknown nor refreshes them. New release changes local geometry,
new observed content recertifies relevant trajectories; incidents/reset/frame
changes invalidate affected evidence; never clear committed obstacles on timeout
or infer new free space. Persistence is distinct from expiry of read token/lease
and freshness of incoming frames. Define the same semantic policy for O and G.

Only reviewed and recorded these new requirements. Goal remains at requested
post3box stop checkpoint; no implementation, simulator or acceptance claim here.
