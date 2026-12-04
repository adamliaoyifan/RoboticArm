# Exact selected suction input capture before map admission

Parent LOADING-TOLERANCE-GO-20261113; subtask SELECTED-INPUT-PIN; generation1;
base/plan493a454c6539d066b055aeb3033b9dc7f663c43b; depends RUNTIME-CONSTRAINT-REUSE.

## Evidence and scope

G full-model04 first box completed; box2 failed before Prepare on stale map.
Driver selected exact acquisition374881000000, but all42detector pin events were
box1. Existing pin hooks run on retained-observation or named-view reads, both
skipped by this early map refusal. Root capture incomplete must remain so.
Do not change detector geometry, fusion, planning, source age, or image estimates.
Do not pin every streaming/detection read: incidental reads could exhaust bounded
capture slots before the actual joined selection. Use existing read-only
GetPickupViewEvidenceV2 for the already joined detection/domain, before map access,
only when the explicit diagnostic capture switch is enabled. Its existing on_read
hook pins exact evaluator inputs. No new perception API or retention/observation.

## Implementation boundary

Focused simulation diagnostic adapter owns optional client, request and receipt.
ObservedPickupPreparation invokes it immediately after exact detection/domain join.
Disabled diagnostic creates no client/effects. Read uses remaining existing observe
deadline; failure is recorded and does not replace detection or trigger motion,
retry, fallback-to-latest or map admission. Later root capture audit remains final
inventory authority, including failures. Existing retained/named-view hooks stay.

## Acceptance and commands

Deterministic source+installed tests with real generated messages and existing
PickupViewService/SuctionInputCapture: enabled exact join pins before deliberately
refused map; returned detection/domain byte-identical; disabled no RPC; mismatched/
missing/expired exact acquisition never substitutes latest; read refusal/transport
failure diagnostic only; repeated same selection idempotent; bounded capture
limits preserved. All cases at least1sample,0fail/errors/skips; finite AND, not
reliability. Existing adopted/read capture and operation pickup recovery regressions
pass. No Gazebo for this component. No unavailable live clock inferred.

Evidence docs/status/evidence/loading_tolerance_go/20261114/selected_input_pin/.
Frozen runner source01/installed01 via scripts/production/run.sh /usr/bin/python3;
build83 via scripts/production/build.sh --evidence .../build83; qualifier checks
stable build inputs and source/install byte equality, original service CDRs, input
NPZ/record and fixture source archive. Exact test list frozen before first run.
T0 revision/dirty/config/commands/counts/timing; T1 selectedidentity/read/pin/map
ordering/result; T2 exact selected frame/domain/view CDRs, evaluator inputs, callback
error and code on failure, one selected-acquisition window.256MiB/case,1GiBcomponent.
Retain failures with fresh names. Missing evidence prevents another scored sim.
After commit, inter-box stationary-map lifetime still requires separate decision
and qualified implementation before G full-model generation5.
