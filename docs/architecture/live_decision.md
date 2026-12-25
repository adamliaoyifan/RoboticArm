# Measured joint decisions in simulation

[Production simulation](../../scripts/production/SIMULATION.md) runs one
headless MuJoCo world on ROS 2 domain 88, localhost only. Its
[observed profile](../../scripts/production/config/observed_cpp_vertical.yaml)
inherits [shared arm settings](../../src/luggage_description/config/arm_operation_shared.yaml).
It enables `operation_cpp_decision`, canonical geometry, event pickup and
LiDAR-only occupancy. The atlas and packing trajectory postprocessing are
disabled. The controller receives the certified timed knots. Hardware has
no C++ decision selector. A refusal ends the request without switching planners.

This page covers **measured pickup**. The separate
[pickup-truth trial](../../scripts/production/SIMULATION.md#operational-saturation)
uses simulated pickup geometry. Its next Prepare refusal remains a raw driver
failure. Only the sealed judge can establish operational saturation for that
world, policy, observation history and bounded search.

Each Prepare sees one incoming box. For a second box, take a fresh observation
after the first release and include the committed cargo in the next scene.
The offline lookahead queue and preloaded fixture are never a source of future
boxes for live selection.

The unit of work is a PrepareJointOperationV2 request, a retained directed
contact observation, a MapSnapshot and its private scene. Freeze world pose
and model before search. Reject a different frame, hull, owner, revision or
content identity. Request IDs bind route bytes to the selected contact and
observed support. The measured owner evaluates at most eight queries per call.
C++ selects the contact and generates six timed legs. Prepare rebuilds payload
geometry and phase scenes, checks release admission and asks the native
certifier to check the exact knots. The existing latest-map finalizer and
issuance registry retain sole authority. Recheck the source after certification.
Forecasts and preloaded fixture truth never enter the observed map.

## Vertical policy

The profile sets `runtime.operation_vertical_policy_file` to `builtin_adaptive`.
This loads the installed [vertical policy](../../src/luggage_planning/config/vertical_adaptive.yaml).
Check the resolved settings, collision margins, policy and digest in
`operation/launch.json`. The policy resolver also understands explicit paths
with the same schema. The production runner accepts only the observed profile.
Use a fresh launch after a change.

The policy stores distances in metres and accepts two to eight distinct
positive release gaps up to 50 mm. The installed version 2 policy tries 50,
15 and 10 mm. Fixed-gap selection is retired.
For positive predicted settlement, Prepare and fresh Execute enforce
the same 70 mm ceiling on the gap plus maximum predicted settlement.
The independent 30 mm settlement bound still applies. Neither limit
certifies actual displacement. The two additional
profiles cross 10 or 5 mm above settlement with 20 mm entry and retreat above
release. The C++ kernel owns the schedule within one deadline. The Prepare
owner checks the selected pose, exact route and native result before issuance.
Adaptive execution retrieves the recorded selection through
`/joint_operation/check_prepared_v3`. Reject policy mismatch, missing authority
or a changed selection before dispatch. V2 remains the compatible interface.
The policy digest is separate from map source identity. Recheck actual
attachment and release geometry. Retain the settled box geometry for the
next observation and require evidence of a fresh map after release.

For LiDAR top coverage, if the original carry views project too few missing
columns, the empty wrist may propose new orientations from up to six spaced
carry poses. Rank only above-top poses that improve projected coverage.
If the first approach fails before any measured carry view, one retry can
instead start from the actual post-release joints. Keep joints 1–4 fixed
for the proposal, limit each wrist change to 45 degrees and require its
predicted coverage to close the deficit. This consumes a carry attempt. Check
each proposed motion against the current scene with the existing IK, connection
and certification ports. After one measured carry view, configured views can
compete again. Keep the three-view cap. Only measured coverage can pass.

## Continuous support in the observed profile

Prepare and Execute use `continuous_plane_contact_v2` with observer elevation
statistics. Both endpoints receive the frozen support policy, thresholds
and `min_support_ratio`. Inspect `operation_profile.json` and the launch
receipt. The minimum support ratio and post-place coverage ratio each
default to 0.60. The runner accepts independent overrides in [0.60, 1.00]
through `--min-support-ratio` and `--post-place-min-coverage-ratio`.

Prepare pins the support settings, minimum ratio and measured bearing in
the sealed candidate identity, together with the elevation evidence digest.
Refresh reads a complete lease before reusing a support decision and
re-evaluates the target when rebinding a lease. Execute checks the
settings and re-admits against each captured lease even with a reusable
collision scene. An unchanged lease cannot acquire a different elevation
digest. Missing statistics or a mixed policy refuse admission. The
collision content hash continues to identify native geometry alone.

The default limits are 30 mm maximum predicted drop, 1 mm upper contact
allowance, 10 mm total coplanarity span, 3 mm RMS including temporal
variance and one degree tilt. They classify measured support. Higher native
occupancy still vetoes the pose.

## LiDAR observations

The observed profile uses `operation_lidar_ray_policy: bounded_surface` with
measured endpoints and LiDAR only. Local surface attenuation and discretized
endpoints conflict with this policy. The owner and readers hash the same
frozen configuration. Checkpoint and restore omit ray history and are
unavailable with this policy.

Under `bounded_surface`, a cargo return that lands in the same cell column
below the recorded voxel's bottom face proves a same-column traversal. It
does not count as grazing, so a stale high surface without current
same-plane returns clears like any other traversed cell. Grazing protection
still applies when the endpoint lands in a neighbouring column just below
the voxel floor, when it stays inside the voxel band, or when current
same-plane returns support the recorded height. No other ray policy is
affected, and timeouts and neighbour-only clearing remain unavailable.

## Engineering run capture

Use a fresh case directory per world. For the engineering run below, limit
the case to 32 GiB and the campaign to 64 GiB. Keep build outputs and external
logs outside the campaign. A new sibling writer invalidates resource
accounting. Preserve failed evidence and measure capture cost separately
before making any performance claim.

| Boundary | T1 | Trigger | T2 window and format | Inspection |
|---|---|---|---|---|
| LiDAR and pickup | sensor receipt, revision, observation | missed join or rejected contact | retained request and sensor ring, compressed inputs | inspect survey and pickup records |
| Prepare | request, scene digest and graph transitions | refusal, timeout, stale source | one complete request through terminal response, JSON and CDR | inspect core input, result and certification messages |
| Execute and commit | plan, barriers, release and map identity | controller or verification refusal | one cycle with physics recording and driver log | compare recorded events and resulting map |

A missing join, incomplete replay or failed cleanup blocks acceptance.

## Run one measured review

Complete the [build and fixture checks](../../scripts/production/SIMULATION.md#build-and-select-the-installed-fixture)
from the workspace root first. Continue in the same Bash session with `P`,
`OUT`, `BUILD`, `ASSETS`, `PROFILE` and `LUGGAGE_SEMANTIC_PYDEPS` from
that guide. Use a new `OUT` for this review. Keep the verified receipt and
installed assets together.

```bash
set -eo pipefail
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
run=("$P/run.sh" /usr/bin/python3)
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 "${run[@]}" -m pytest -q -p no:cacheprovider \
  src/luggage_decision_core/test/test_live_decision.py
common=(--domain 88 --build-receipt "$BUILD" --newton-assets "$ASSETS"
        --profile-config "$PROFILE")
mkdir -p "$OUT/cases"
```

Before each launch follow the [lifecycle rules](../../.cursor/rules/sim-lifecycle.mdc).
Wait for a free slot, no residual processes or pidfile and zero clock
publishers. The [one-shot rehearsal](../../scripts/production/SIMULATION.md#readiness-without-motion)
supplies the arm, cycle and both sensors. It cannot authorize motion.

```bash
"${run[@]}" "$P/rehearsal.py" "${common[@]}" --evidence "$OUT/ready" \
  --newton-clock-steps 40000 --wall-time-s 600 --cleanup-time-s 90
jq -e '.outcome == "STARTUP_READY" and .scored_units == 0' "$OUT/ready/summary.json"
```

Require the sealed `ready` pass and matching `READY_ONLY` driver in
`ready/attempt01/`. Check [owned teardown](../../scripts/production/SIMULATION.md#one-owner-and-one-clock)
and a free slot again. Only when authorized to run one measured box,
use the following command. It requests a single sweep and scopes the optional
detector support capture to this world.

```bash
case_dir="$OUT/cases/carryon"
ELFIN_SUPPORT_CAPTURE="$case_dir/support_inputs" \
  "${run[@]}" "$P/simulation.py" "${common[@]}" --evidence "$case_dir" \
  --newton-arm --newton-cycle --newton-sensors both --newton-clock-steps 60000 \
  --start --box-count 1 --entry-survey-config "$P/config/entry_survey_single_sweep.json" \
  --case-disk-limit-gib 32 --campaign-disk-limit-gib 64 --campaign-root "$OUT/cases"
```

After teardown inspect `manifest.json`, `operation/launch.json`,
`operation/prepare/cpp/<request ID SHA-256>/`, `operation/driver/manifest.json`
and `teardown.log`. Retain the original process exit, `evidence.json` seal
and `acceptance.json`. For a successful run require exit 0 and both offline
checks below. Give both readers the world root. Write new results outside
the sealed world.

```bash
review=$(mktemp -d "$OUT/review.XXXXXXXX")
jq -e '.engine == "mujoco" and .mode == "environment_execution" and .verdict == "PASS"' \
  "$case_dir/acceptance.json"
"${run[@]}" "$P/accept_simulation.py" "$case_dir" --output "$review/recheck.json"
cmp "$case_dir/acceptance.json" "$review/recheck.json"
"${run[@]}" "$P/verify_live_decision.py" "$case_dir" > "$review/decision.json"
```

This functional review covers a single measured box. It cannot qualify
a workload, a capacity limit or hardware.

## Historical review units and verification

The original integration used the following review matrix. Keep these
targets with their recorded revisions and layouts.

| PR | Deliverable | Verification and refusal controls |
|---|---|---|
| 01 | Live decision input and route adoption | Installed native core and Python adapter. Change contact, observation, map, transform, route digest and timing. Refuse before issuance. |
| 02 | Simulation selection and full cycle | Build with scripts/production/build.sh, check install, rehearse startup, then run simulation.py with one measured box. Require C++ selection, native certificate, actual attachment and release, fresh top, return and map commit on the same request. |
| 03 | Build and regression repairs | Build with testing enabled and disabled. Repeat historical failing planning and preload tests, including invalid scenes. |
| 04 | World consistency | Compare pinned poses and dimensions at preload, occupancy, preparation, refresh and post-release. Reject invalidated sources and stale candidate reuse. |
| 05 | Survey and removal after PR 02 | Five paired G cases. At least 90% correct top, 75% known volume, no collateral loss or empty steady windows. Check real traversals independently of unknown cells. |
| 06 | Planning after PR 02 | Replay A and B to 10 certificates each, G404 under 5 s preferred and 10 s hard. Compare A08 duration and independent controller samples without changing margins. |
| 07 | Integrated verification | Repeat current-site simulation with the selected revisions. Separate historical replay and measured results. |

For archived two-box runs with `driver/manifest.json` and `runtime/launch.json`,
`scripts/production/verify_vertical.py` checks both receipts, map progression
and prior cargo identity. `replay_vertical.py` measures only kernel and
native verification. Preserve original support settings, including any
`ELFIN_SUPPORT_POLICY` and `ELFIN_SUPPORT_THRESHOLDS` inputs. The archived
`native_horizontal_contact_v1` policy at 0.6 retains the legacy candidate ID.

For the [archived G surveys](../../scripts/production/uld_scan_audit.md),
the whole-operation result was `not_evaluated`. The survey audit scored
the frozen return map against the fixture after execution. It compared the
highest measured occupied cell with the reference top within one 20 mm
layer on 1,612 interior columns and measured the known fraction of 570,825
active cells. Keep each launch and its original audit separate.

## Historical empty-container validation on 2026-12-15

The [mixed-load report](../../plans/2026-12-15-occ-closure.md) covers the
adaptive C++ profile at `39397e56`. The five scored Gazebo sequences completed
25 of 30 presented boxes. All five stopped before their ten-box limit. A
separate repeat of sequence 2 completed ten boxes with six certified legs
per box and fresh map handoffs. This run does not qualify hardware or the
preloaded G scene.

The archived sequence 3, box 5 input passed native certification in three
replays with the release-edge search from `9cf7ff01`. The live run used a
different, stacked placement. The historical map change between revisions
5283 and 5957 still needs a separate release check at the original pose.

## Historical local review ledger for 2026-12-14

These entries record the initial integration at the listed revisions. See
the [adaptive vertical results](../../plans/2026-12-14-adaptive-vertical-results.md)
for the subsequent A/B recertification and live two-box runs. The A10 refusal
below belongs to the earlier kernel.

| Review unit | Local revisions | Evidence or remaining gate |
|---|---|---|
| 01 and 02 | `00cc9eaa`, `af04f5b4`, `b2543e27`, `c05be52f` | The binding uses the active certifier limits. Ten route and contact tests include altered knots, transforms, phases and requests. |
| 03 | `4a15e46d`, `3a1b1f01`, `d63826fb`, `f2622491`, `5794313c`, `4f746d53` | Rebuild with BUILD_TESTING both ON and OFF. Run CTest in luggage_decision_core, luggage_gazebo and uld_occ_observer. The observer defaults to Release when no configuration is supplied. |
| 04 | `a901651d`, `be188eaf` | Confirm source generation and revision continuity, unique cargo ownership, measured release pose, committed geometry, native certificate and return. Six negative replays rejected. |
| 05 | `85b5f0ed`, `dcb3a2bf`, `450c4257` | G still misses both coverage thresholds. Modification and removal under a changed viewpoint, steady-state windows and A–F remain open. |
| 06 | `8c49eb1a` | A7–A9 certified on the resumed A path. A10 reached 144 attempts with no certificate. B fixed-input selections stayed identical. Full B recertification, G404 and A08 performance remain open. |
| 07 | `b2543e27` and `144941b9` | Both one-box engineering runs passed. The latter includes the survey, observer, planning and world changes. Hardware and scored multi-box acceptance remain separate. |

Local evidence lives under `docs/status/evidence/live_decision/20261214`.
The two cases use different revisions. They establish functional execution,
without establishing a speedup. The native certificate uses the original
request and response bytes. The settled target follows measured attachment
FK. A retained envelope stays in the world until a separate proof qualifies
a reduction.

| Case | Prepare wall seconds | Native samples | Map at prepare / commit / completion | Released top matched |
|---|---:|---:|---|---:|
| cases/run08 | 5.396 | 7,006 | 208 / 1098 / 1233 | 90.11% |
| cases/run09 | 6.279 | 4,876 | 207 / 734 / 1067 | 91.79% |

The five G01–G05 return maps gave median correct top 86.85% and known
volume 70.69%. The historical single-sweep medians were 85.73% and
72.02%. One separate two-view run G21 gave 86.17% and 64.29%. The
single-box top ratio measures only the released payload and cannot qualify
the ten-box scene. At that revision the profile remained opt-in pending coverage review.
