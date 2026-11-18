# Measured failure-window repair

Scope: runner-owned sensor snapshots and actual coverage consumer; no product/motion/observer/IDL/profile/workload change. Claim04:21 after GEN7 terminal StopAck and exact2335-file identity release. Product source2275/native/install273 remain unchanged. Historical raw/evaluator verdicts are preserved and root adds separate adjudications.

## Direct cause, including review failure

GEN6 seed0/1 and GEN7 ended failure handling with25s stationary hold before the only snapshot. Their512MiB cache retained~15.4s, so no pre-failure camera/joint/TF bytes survived. GEN7 failure305.85..305.86sim s; earliest retained RGB318.718s. A latched static TF made bag-wide duration334.33s; the evaluator incorrectly called that a full-session window. Earlier request/reference allowance repairs missed this final time-coverage contract. Root should have consumed the per-topic measurement before freezing GEN7; the missed check caused another incomplete evidence attempt. This is now an executable parent gate, not another prose warning.

`root_timing_analysis/seed{0,1,2}_failure_window.json` preserve read-only timestamp proof. Candidate/selected input CDR, reference scope and actual completion/stop facts remain usable; none establishes the missing continuous T2 window or retrospectively passes the old campaign.

## Implementation

`FailureSnapshots` in `scripts/production/failure_window.py` latches the existing failure-hold journal, owns one immediate pre snapshot and one measured-clock post snapshot. Normal final snapshot remains; repeated polls never retry mutation RPCs. At most3 snapshots/1.5GiB retained payload, unchanged512MiB live ring/25s hold/product deadlines. No new ROS node or robot action in production.

After writers close, the official CLI binds failed-stage host endpoint to adjacent actual joint-clock samples and checks raw RGB/depth/info/joints/TF separately: >=10s pre,>=5s post, no missing-window gap>1s. Clock host/sim brackets must be available/bounded; missing data or failed RPC receipts refuse. A verified successful driver with no failed stage is not_evaluated; an incomplete driver without its failure event cannot pass. `simulation.py` consumes this real verdict before final capture completeness.

## Verification

- `native_controls_result01`: actual ROS Humble rosbag snapshot service/real512MiB cache, synthetic nominal15Hz image load, actual passive metric writer and existing probe. Same parent `wait_owned_client`/snapshot boundary. Healthy three snapshots PASS: all five topics>=14.03s pre,>=27.04s post, max required-window gap<=0.23s. Delayed-final-only control INCOMPLETE/T2_PRE_WINDOW_SHORT; measured retained16.17..16.31s is less than25s and greater than10s. Total native db bytes1,784,111,104. No Gazebo/product samples or reliability estimate.
- Native control source before a later audit-only no-refusal hardening is preserved as `native_qualified_failure_window.py`. Collector state/control behavior unchanged on valid journals. `audit_controls_result02` rejudges actual native healthy/delayed bytes with final official judge:12/12 expected outcomes, including all three historical negatives and seven synthetic index controls. No native record was overwritten or re-run to hide a failure.
- Full source closure `offline_final`:656 exact collected/executed parents,153 subtests,0 fail/error/skip; actual argv/exits and identity proof retained. Focused actual parent CLI/trigger cases cover malformed journals, failed receipts, missing stage/bracket/topics, gaps, repeated polls and no-sample applicability.
- Installed273 pass, product source2275/native/profile/workload identity unchanged; skill quick_validate pass. New collector-only source is explicitly changed; no product rebuild claimed.

Controls are one sample per distinct behavior, AND over their expected outcomes, not a population success-rate gate. Required-window retention is demonstrated only at this measured load; future overload must fail the actual coverage consumer rather than silently pass.

## Follow-up scope

Freeze GEN8 with three fresh mixed30-cap sequences, same seeds/mix and no packing strategy change. Explicitly additional attempts because old required T2 windows cannot be recovered. No partial sequence splicing. Actual3box3/3 is identity-reused in unchanged product scope: the new failure-snapshot branch was not reached there; new failure capture is independently native-qualified. A fresh happy-path3box would not exercise this collector defect. Root must report new full-window workload results separately, not replace old ones. Global frame27 and physical maximum remain unestablished.


### Scope correction after alternate-provider review

The missing pre-window conclusion above is exact for `sensor_window` SQLite,
not for every upstream provider. The existing per-box observer CDR rings also
contain RGB/depth/info/joints/TF. `root_timing_analysis/observer_window_review.json`
binds each to the actual failure host endpoint: relevant per-topic pre spans
are9.9437..10.0153s, with post data retained. Thus most causal input remains;
claims that all upstream pre-failure data was absent are too broad and are
withdrawn. Earlier per-box providers cannot be joined by min/max alone because
they have long gaps before the final failure. The old strict per-topic10s bar
is still not demonstrated by every topic, and the canonical replay bag lacks
the pre-window. New snapshot capture is an explicit stronger unified replay
artifact, not evidence that the old observation/stop facts were false. Host
observer-index spans and ROS bag spans are named separately, never added.
