# Measured joint decisions in simulation

The [standard simulation profile](../../src/luggage_gazebo/config/joint_operation.profile.yaml)
leaves `operation_cpp_decision` off. The [adaptive C++ profile](../../scripts/production/config/observed_cpp_vertical.yaml) selects
it with canonical geometry, LiDAR-only occupancy and event pickup. It disables
packing trajectory postprocessing to preserve the exact timed knots. Hardware
has no C++ decision selector. A refusal ends the request without switching planners.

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

The measured C++ profile sets `runtime.operation_vertical_policy_file` to `builtin_adaptive` to load
the installed `luggage_planning/config/vertical_adaptive.yaml`. An explicit
policy path uses the same schema. All distances are in metres. Restart the
stack after a change. The launch receipt records the
effective configuration and its digest. The experimental selector requires
the observer, C++ decision owner, disabled atlas and disabled postprocessing.

Fixed-gap selection is retired. Enabling C++ without a custom policy uses
the installed adaptive policy. Supply two to eight distinct, positive gaps
up to 50 mm. The installed version 2 profile tries 50, 15 and 10 mm.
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
The offline audit `scripts/production/verify_vertical.py` checks both boxes,
their individual receipts, map progression and prior cargo identity.
`replay_vertical.py` measures only kernel and native verification.

## Review units and verification

| PR | Deliverable | Verification and refusal controls |
|---|---|---|
| 01 | Live decision input and route adoption | Installed native core and Python adapter. Change contact, observation, map, transform, route digest and timing. Refuse before issuance. |
| 02 | Simulation selection and full cycle | Build with scripts/production/build.sh, check install, rehearse startup, then run simulation.py with one measured box. Require C++ selection, native certificate, actual attachment and release, fresh top, return and map commit on the same request. |
| 03 | Build and regression repairs | Build with testing enabled and disabled. Repeat historical failing planning and preload tests, including invalid scenes. |
| 04 | World consistency | Compare pinned poses and dimensions at preload, occupancy, preparation, refresh and post-release. Reject invalidated sources and stale candidate reuse. |
| 05 | Survey and removal after PR 02 | Five paired G cases. At least 90% correct top, 75% known volume, no collateral loss or empty steady windows. Check real traversals independently of unknown cells. |
| 06 | Planning after PR 02 | Replay A and B to 10 certificates each, G404 under 5 s preferred and 10 s hard. Compare A08 duration and independent controller samples without changing margins. |
| 07 | Integrated verification | Repeat current-site simulation with the selected revisions. Separate historical replay and measured results. |

## Engineering run capture

Run one headless stack. Use a fresh case directory and inspection of
manifest.json, prepare records, launch log and driver result before teardown.
The initial run is functional and unscored. Bound one case at 32 GiB and
the campaign at 64 GiB. Preserve failed evidence. Measure capture cost
separately before any performance claim.

| Boundary | T1 | Trigger | T2 window and format | Inspection |
|---|---|---|---|---|
| LiDAR and pickup | sensor receipt, revision, observation | missed join or rejected contact | retained request and sensor ring, compressed inputs | inspect survey and pickup records |
| Prepare | request, scene digest and graph transitions | refusal, timeout, stale source | one complete request through terminal response, JSON and CDR | inspect core input, result and certification messages |
| Execute and commit | plan, barriers, release and map identity | controller or verification refusal | one cycle with physics recording and driver log | compare recorded events and resulting map |

A missing join, incomplete replay or failed cleanup blocks acceptance.

## Run the review units

Use a fresh evidence directory, outside the build prefix. Source the workspace
first. The semantic dependency directory must match the local inventory.
Keep logs and build outputs outside the simulation campaign directory. A
sibling writer during capture invalidates the resource accounting.

```bash
set -eo pipefail
source scripts/setup/env.sh
export ROS_DOMAIN_ID=183 ROS_LOCALHOST_ONLY=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
out="$PWD/docs/status/evidence/live_decision/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out/cases"
bash scripts/production/build.sh --evidence "$out/build"
run=(scripts/production/run.sh /usr/bin/python3)
"${run[@]}" scripts/production/check_install.py --output "$out/install.json"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 "${run[@]}" -m pytest -q -p no:cacheprovider \
  src/luggage_decision_core/test/test_live_decision.py
common=(--build-receipt "$out/build/manifest.json" --domain "$ROS_DOMAIN_ID"
  --semantic-deps "$HOME/.cache/elfin-semantic/20261112-operation-g1"
  --profile-config "$PWD/scripts/production/config/observed_cpp_vertical.yaml"
  --occupancy-backend observer --observation-sources lidar)
```

Before **each** launch apply the exclusive stack and clean-room checks in
[the simulation lifecycle](../../.cursor/rules/sim-lifecycle.mdc). Stop
the previous owned launch and inspect the teardown result. The production
runner uses the owned process group. An existing foreign stack must finish
before taking the slot. Run startup first.

```bash
"${run[@]}" scripts/production/rehearsal.py --evidence "$out/ready" \
  --wall-time-s 350 --cleanup-time-s 90 "${common[@]}"
```

After startup passes and the slot is clean, run one box. A successful
control requires both the simulation result and the audit.

```bash
case_dir="$out/cases/carryon"
export ELFIN_SUPPORT_CAPTURE="$case_dir/support_inputs"
survey=(--start --map-initialization observed-only
  --entry-survey-config scripts/production/config/entry_survey_single_sweep.json
  --case-disk-limit-gib 32 --campaign-disk-limit-gib 64)
"${run[@]}" scripts/production/simulation.py --evidence "$case_dir" \
  --box-count 1 --capture-physics --capture-suction-inputs "${survey[@]}" "${common[@]}"
"${run[@]}" scripts/production/verify_live_decision.py "$case_dir"
```

For the G survey repeat separately with a fresh case name per launch. Use
`--entry-survey-only --stack14-case G` in place of the box and capture flags.
Run `scripts/production/uld_scan_audit.py --run "$case_dir" --output "$out/scan"`
with the same production runner. The whole-operation audit reports
`not_evaluated` for survey-only runs. Score only the frozen return map,
using the fixture after execution. Report the highest measured occupied
cell within one 20 mm layer of the reference top on the 1,612 interior
columns, and the fraction of 570,825 active cells which are known.

The experimental profile selects `operation_lidar_ray_policy: bounded_surface`
with measured endpoints and LiDAR only. Local surface attenuation and
discretized endpoints conflict with this policy. The owner and readers hash
the same frozen configuration. Checkpoint and restore are unavailable with
this policy because they omit its ray history. Ordinary launches continue
to use the recorded policy.

Under `bounded_surface`, a cargo return that lands in the same cell column
below the recorded voxel's bottom face proves a same-column traversal: it
does not count as grazing, so a stale high surface without current
same-plane returns clears like any other traversed cell. Grazing protection
still applies when the endpoint lands in a neighbouring column just below
the voxel floor, when it stays inside the voxel band, or when current
same-plane returns support the recorded height. No other ray policy is
affected, and timeouts and neighbour-only clearing remain unavailable.

## Empty-container validation on 2026-12-15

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

## Local review ledger for 2026-12-14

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
the ten-box scene. Retain the opt-in profile while coverage is unresolved.

### Opt-in continuous support

The measured C++ simulation path reads `ELFIN_SUPPORT_POLICY` at startup
(default `native_horizontal_contact_v1`). Both endpoints must select
`continuous_plane_contact_v2` and enable observer elevation statistics.
Prepare pins the support settings, minimum ratio and measured bearing in
the sealed candidate identity, together with the elevation evidence digest.
Refresh reads a complete lease before reusing a support decision and
re-evaluates the target when rebinding a lease. Execute checks the
settings and re-admits against each captured lease even with a reusable
collision scene. An unchanged lease cannot acquire a different elevation
digest. Missing statistics or a mixed policy refuse admission. The
collision content hash continues to identify native geometry alone.

Both processes may supply the same JSON object in `ELFIN_SUPPORT_THRESHOLDS`.
Unspecified limits default to 30 mm maximum predicted drop, 1 mm upper
contact allowance, 10 mm total coplanarity span, 3 mm RMS including
temporal variance, and one degree tilt. These experimental limits only
classify measured support. Higher native occupancy still vetoes the pose.
The ROS `min_support_ratio` must match on both processes. The default
native policy at 0.6 retains the legacy candidate ID.
