# Policy, Atlas and dual-backend sensor execution

- author: codex/gpt-6
- status: implementation authorized by user
- base_revision: 5dcf60bc6e8815ab3162ee96f99c7d29cc7c83e5
- owner: eng/codex/gpt-6

## Requirements and order

P0 freezes actual production entry, installed/source identities and input wiring.
P1 supports observer/grid_g with rgbd, lidar and rgbd_lidar; lidar means OCC
Livox-only, not removal of RGB-D grasp perception. Depth must follow valid paired
input around 15 Hz instead of polling at 5 Hz. Preserve acquisition stamps,
bounded exact-time TF wait, stationary integration and explicit drop reasons.
Static ULD observations persist through return-to-pickup; preserve original times,
unknown cells and lifecycle invalidation. Lease expiry is not world expiry.

P2 preserves floor-first then deep-first within support layer, four directed
headings and zero nominal side gap. Diversification must not reorder execution.
Candidates continue beyond the first truncated batch under one request budget.
User explicitly allows an already certified shallow fallback when deeper search
has not completed; record that incompleteness rather than declaring unreachable.
Tightness, motion uncertainty, release height and measured support remain separate.

P3 qualifies Atlas identity and actual multi-branch/contact-transit/portal use,
then compares native online IK, existing Atlas and enhanced Atlas under identical
inputs. No status-only benefit claim. Successful execution cache requires current
full certification. Follow ATLAS_ROUTE_TOLERANCE_EVALUATION_20261113.md for
16 strata and seeds 0/1/2; absent strata/controls are not_evaluated.

P4 runs automatic three-box cases without floor/stack task overrides, followed
by mixed-size capacity. Floor-first, then deep-first is the current user policy;
deep-stack-before-outward is superseded. Historical explicit-stack baseline is
functional evidence only.

## Implementation and behavioural acceptance

1. Input wiring: all six backend/source combinations produce exactly one owner,
   optical/LiDAR subscriptions only for selected modalities, common native
   resolution and provenance. Lidar-only must work with no optical OCC messages.
2. Depth: acquisition-pair-driven bounded conversion, no duplicate output;
   3 independent 60 s stationary 15 Hz valid-input windows must each emit at
   least 95% of complete valid pairs. Record ingress, conversion, TF/self-mask,
   admission and integration separately. Moving/invalid input is not free space.
3. Persistence: behavioural controls for old measured map, view departure,
   repeated content, new occupied region and reset. Preserve original times;
   changed content recertifies, lifecycle reset refuses old identities.
4. Policy: a deep executable proposal wins before retained shallow/interior
   alternatives; floor wins before stack; failed branches continue; subsequent
   batches can find a legal proposal; budget exhaustion is SEARCH_INCOMPLETE.
5. Full-model integration: observer/grid_g x three source modes, one autonomous
   three-box workload per combination. Report physical containment separately.
6. Capacity: freeze existing generator/config and first 64 mixed-size boxes for
   seeds 0/1/2. Old/new policy paired on O+Depth (3 pairs); other five combinations
   use seed 0. Online planning reads observations only. Report count, nominal
   utilization, layer/depth/heading, gaps, fallback reasons and stage timings.
   Stop distinguishes no finite-grid geometric slot, incomplete search,
   insufficient observation, execution failure and 64-box experiment limit.
   No stop proves globally optimal packing or fleet reliability.

Deterministic controls require every expected verdict, not a probabilistic gate.
Finite integration runs are functionality samples, not success-rate estimates.
Performance distributions include sample counts, median/p95/max; no new production
latency threshold. Independent evaluator is dispatched only after harness and
case/revision freeze, never modifies the scored implementation.

## Revision, evidence and simulation procedure

Implementation is staged and each stage gets focused behavioural tests, source
and installed verification, then its own commit. Preserve foreign dirty files.
Record effective model/scene/config/map/Atlas and source/install hashes before
scoring. Startup rehearsals are unscored and may repair wiring. Scoring freezes
all relevant inputs and commands; failures retain artifacts before teardown.

Before live scoring, seal an execution manifest with exact commands, budgets,
machine, repetitions, capture window and size caps measured during rehearsal.
T1 records each sensor/TF/filter/fusion, snapshot, placement, IK/connector,
certification and execution boundary. T2 retains exact failed inputs/outputs and
bounded original sensor/TF context. Use the existing per-box bounded capture
mechanism; validate its capacity/window against rehearsal latency before scoring.
Do not start a second Gazebo world. Missing replay-critical data means incomplete
evidence. Simulator truth remains separate from all online planner inputs.

## Scope boundaries

No sim-specific generic perception tuning, 0.1 mm rounding policy, blanket 2 mm
ignore rule, new uncertainty padding, release-height change or contact relaxation.
Attachment is fixed after suction. Existing measured/static-world assumptions
do not imply an available hardware collision detector. New high-impact choices
outside this contract require a recorded review with the user.

## Pointers

- docs/architecture/placement.md
- docs/architecture/cargo_grid.md
- docs/architecture/sensor_data_pipeline.md
- docs/plans/ATLAS_ROUTE_TOLERANCE_EVALUATION_20261113.md
- docs/status/evidence/loading_tolerance_go/20261115/o_rgbd_checkpoint_01/REPORT.md

## User scope supersession: O only, G frozen (2026-11-15)

G-specific development, acceptance and capacity runs are paused by the user.
Follow G_BACKEND_FREEZE_20261115.md for the frozen baseline, evidence limits
and active O-only matrix. Earlier six-mode requirements are historical and
are superseded only as to backend scope; O gates and evidence rules remain.
O+RGB-D autonomous04 passed functionally; third sampled enclosure coverage
failed separately. O+Livox-only and O+mixed remain unexecuted.
