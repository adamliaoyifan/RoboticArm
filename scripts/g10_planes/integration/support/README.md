# S0 held-box replay

Run on an isolated host with the dedicated D2-based Release install and a clean checkout. This fixture opens three local planning services. It has no actuator, production plan issuance or shared map publisher. The services use the S20 scene-based URDF and SRDF, the configured static work surfaces and a controlled cuboid with front opening. No pickup messages are required.

The trial uses a 1.2 × 1.2 × 1.58 m empty cuboid at (−1.50, 0, 0.53) m in world coordinates. Its floor is at container Z = 0. All five 20 mm walls are outside the usable cuboid. The fixture approximates the available height in the deployment configuration, rounded down to the 20 mm grid. It does not represent the airport ULD mesh. The wrist starts at (−0.47, 0.42, 1.31) m. The local +Z tool axis points down. Every case uses the same joint vector. The exact known rigid box has centered attachment with zero geometry uncertainty. The recorded mass uses the catalog volume fit. Dynamic load retention is outside this kinematic trial.

```bash
export G7_UNDERLAY="$PWD"
root=scripts/g10_planes/integration/support
out=$(mktemp -d "$HOME/RoboticArm-master/docs/status/evidence/g7-prescan/S0-XXXXXX")
"$root/run.sh" unit "$out/unit" 183
"$root/run.sh" smoke "$out/smoke" 183
"$root/run.sh" controls "$out/controls" 183
"$root/run.sh" timing "$out/timing" 183
"$root/run.sh" matrix "$out/matrix" 183
```

Choose an unused local ROS domain. Each invocation needs a fresh output path. The optional `HELD_SHARD` value 0 through 4 partitions the matrix by CSV row index modulo 5. Account for all five partitions with `python3 -B -m g10_planes.integration.support.audit_held matrix "$out"/matrix{0..4}/native` after sourcing `scripts/g10_planes/f06f/env.sh` and adding `$PWD/scripts` to PYTHONPATH. Timing uses one warm-up pair and five subsequent pairs of carryon and R08. There is no equivalent held-start D2 time baseline. Record absolute wall and virtual motion durations separately.

Read `native/results.jsonl`, the per-request selection, attempts, path, feedback and observation records, and the service CDR manifest. A path needs three native proofs. The ideal controller reads back joint positions at the requested times. The release feedback pose drives an inelastic level-floor landing and a second independent check of the retreat against that retained body. The controlled camera uses the settled body to generate optical returns. The native observer integrates them and D2 must adopt a fresh top, then reject the original target on the new occupancy. Fresh-top coverage alone cannot establish payload dynamics or real camera visibility. The moment the fixture loses confirmation it stops with the corresponding ownership state.

For an independent geometry survey, source `scripts/g10_planes/f06f/env.sh` and `scripts/g10_planes/r1948_common.bash`, add `$PWD/scripts` to PYTHONPATH, run `build_r1948_restore "$out/restore"`, then `python3 -B -m g10_planes.integration.support.r1948 "$root/CASES.csv" "$out/restore" "$out/survey"`. Restore the original R1948 checkpoint without editing it. This survey never starts motion. It reports eight directions plus the upright automatic query for each size.

The transfer planner previews the box corners at 15 interior joint samples. If a corner would reach a side wall, it proposes a common wrist waypoint at (−0.61, 0.10, 1.31) m with yaw −30°. The preview only selects an approach. D2 connects every edge and checks the complete timed motion, including the turn. A timeout gives no conclusion about the remaining poses. The initial joints and placement ranking stay fixed.

After retreat the private port applies the production finalization diff exactly once. The observer keeps its original pages under `native_`. For the subsequent query the fixture expires the initial empty declaration throughout the cuboid. Sensor cells remain unchanged. Unseen cells lose their free status. The audit decodes both sets of pages, native requests and responses, feedback joints, archived scenes and actual failure contacts.

## Verify the four controlled carryon poses

Use `"$root/run.sh" rest "$out/rest" 194` in a fresh local domain. It solves WDH 0°, DWH 90°, WHD 180° and HWD 90° from scratch. It repeats WHD with an obstacle in the lateral withdrawal path. Only the four unblocked cases should finish. Keep these results separate from the 135-request reference matrix.

In this revision a side exit uses the common approach. HWD adds an alternative wrist pitch seed derived from the approach. Both changes affect offline motion proposals only. The extra verification process is opt-in. A three-knot carry with zero speed and acceleration at the middle knot can be checked on two independent native services. Every time and position sample must match the original timed leg. Each half includes the shared stop. Release and retreat remain entire legs. The deadline applies to all checks together. No motion is dispatched and the replay still follows the original unsplit trajectory.

A late second reply cannot authorize motion. The audit accepts a recorded carry rejection only when the controller kept the payload at the starting joints, the first proof matches its wire bytes, and the second check timed out without issuing a certificate. The late reply must match the request, route, scene, and model. Its payload can be a valid proof or a native `BUDGET_EXCEEDED` refusal. Both cases remain incomplete trials.

## S0b held collision scenes

Use a clean D2 Release underlay with identical package sources. The driver builds
a private pybind11 codec in the evidence directory. It starts no ROS nodes.
From the worktree root run

```bash
export G7_UNDERLAY="$HOME/ADAM/g7-held-placement"
base="$HOME/RoboticArm-master/docs/status/evidence/g7-prescan"
nice -n 15 scripts/g10_planes/integration/support/run_maps.sh \
    "$base/held-S0-20261226" "$base/held-S0b-replay"
```

The adapter takes an S0 held case, matching immutable snapshot and settled world
transform. It derives height from the settled orientation while retaining the
original TCP attachment. Each new request uses the exact D2 native partition up
to 20,000 boxes inclusive. Only an overflow without published cargo can use the
existing height envelope. Added cells stay private to collision checking.
The codec appends separate ROS box objects to the carry and retreat messages.
The audit decodes both, compares every remaining field against S0 and maps
world boxes back to grid faces, including a clipped top layer.

The two-axis timing probes use a centered diagnostic pose with the configured
static scene. They establish map capacity only. Timing starts from each frozen
map and unloaded scene and ends after both decoded audits, excluding checkpoint
restore, offline test setup and evidence writes. Read `results/trials.jsonl`
for one warmup and five cold builds per case, map and axis, `results/phases/`
for CDR by SHA-256 and `results/summary.json` for per-group measurements.
There is no equivalent two-phase held audit on D2. The absolute ceiling is
12 s per build. `results/paths.json` covers the original S0 matrix paths and
their actual sampled requests. The controlled empty volume excludes voxel
intersections for every body throughout each interval. This proof refuses a
nonempty volume. R1948 supplies no eligible paths in the frozen survey.

## Controlled raised placements

Run `"$root/run.sh" raised "$out/raised" 195` on a clean Release build with a fresh local ROS domain. The driver uses one standard case on a single pad and one carryon across two measured pads. Geometry uses the occupied top voxel edge for motion. Fixture contact uses the measured uncertainty interval and qualified controlled load. The gap contributes no support. The old column verdict stays in each record. Only independent support, lower guard and both body checks can supersede `unknown_above_floor`. A missing body or release voxel still refuses the target. A missing tool or retreat voxel must stop native certification.

Read `native/unknown.json`, both `native/raised-*/audit.json` and `hot.json`. A queried or manually selected target has no execution authority. The placement tests include changed-owner, calibration and identity refusals. The first hot round is warm-up. Five more rounds reverse order. The post-release fixture withdraws the empty declaration and expires earlier free readings hidden by new hits. The raw pages remain available for independent comparison. No installed packing or motion call opts into this driver.

## One supplementary observation with a held load

Run `"$root/run.sh" recovery "$out/recovery" 195` in an unused localhost domain. Each of the five requests starts from R08 at the original joints. The separate WDH-preferred request tries two D2 positions per heading, then turns to DWH. The position fixture has a 10 mm tab and the turn fixture a full-width bracket. The first descending payload intersects each bracket at 0.40 m, above its release volume. The automatic policy comparison retains the original D2 shortlist.

The optical case withholds one cell from the right observer. After all four upright headings fail the controlled observer has a single chance to expose it. The task consumes that chance before acquisition. A different timestamp, map version or remote return is insufficient. Only a matching new observation in the original scene allows rebuilding the catalog. Tool gaps require a supplied swept-cell witness and a new sensor free ray through the voxel. Motion refusals alone never imply a missing observation. Replanning ends before the first controller sample. Inspect each attempts file, both optical receipt logs and the final release count.

The budget is eight candidates across both snapshots, 35 seconds of preparation, at most 30 seconds of solving and 20 seconds for the one observation within that preparation budget. A full 20-second reservation must remain to start the observation. Feedback and retreat are never retried from the old start state.

## Full acceptance from a held box

Use `"$root/run_acceptance.sh" "$out" 197` on the isolated Release worktree with ten unused local domains. The controls, raised contacts and recovery run first. The seven worlds run as separate native service groups. Each group resets its private scene for every request. Eight fixed directions and the upright automatic control are separate requests. The flat and side cases reuse the same scene geometry with independent solves. The R08 turn fixture excludes WDH at the entry height in the tested catalog. A direction without a route has no post-release score.

The 30 s solver cap and 35 s preparation cap include a 0.5 s reserve for native cancellation. The earlier 20 timed-out carry requests took up to 0.324 s to return after cancellation. Neither the 2 s independent certification limit nor contact thresholds change.

The last stage reads the sealed R1948 checkpoint. There are no source-qualified surface or mechanical measurements for this map. Only the original occupancy query may propose a field candidate. Its per-request records keep both motion and feedback unassessed when the candidate pool is empty. An admitted field candidate requires an independently bound held scene before a field result may be certified.

For the sealed campaign, run `PYTHONPATH=scripts python3 -B -m g10_planes.integration.support.audit_outcomes "$out" > "$out/outcomes.csv"`. The report keeps the raw terminal reason and marks requests with an expired native stage separately from requests that exhausted the shortlist without a local branch. Neither proves that no geometric placement exists. An accepted field candidate stops this refusal-only report until its physical scene and trajectory are reviewed.

## Read-only release distance check

`entry_reach.release_reach` takes settled centres in the container frame, one
directed `PlacementRotation`, and the original `T_tcp_box` transform. Supply
the full interval of possible centre heights and the TCP error limits in
metres and radians. The defaults describe an exact target. Test each allowed
heading separately. Only a strictly positive separation beyond the numerical
guard proves exclusion. A retained row still needs an IK and route check.

Run `test_entry_reach.py` with the R1948 `survey`, `CE`, `probe` and fresh
`ENTRY_OUT` directories exported for archive replay. The test writes
`reach/inputs.json`, one compressed array per direction, the separate
automatic control, endpoint and FK checks, and timings. The survey and
candidate order stay unchanged.

## E1B offset hypotheses

Use `entry_offsets.study_pre_pick` before attachment only. It keeps the directed
box target fixed and moves the tool in the original box W,D plane. The ideal
CAD rectangle and edge margin restrict the sampled grid. They cannot establish
a seal, payload retention, a collision-free path or a place permit. A fixed
attachment is rejected. An unresolved search reports only its sampled budget.

Use the E1A environment and a fresh `ENTRY_OUT` directory. Run
`python3 -B -m pytest -p no:cacheprovider -q scripts/g10_planes/integration/support/test_entry_offsets.py`.
The ten archived targets use a 10 mm grid, at most ten surviving offsets and
three frozen seeds per offset. Read `offsets/summary.json` for the FK witness
and results within 20, 40 and 60 mm. Each NPZ stores every W,D offset, the
world tool position, orientation and nominal reach gap.

### Independent entry checks (E3B)

The legacy field trace has one first reason per candidate. Read the fixed snapshot and original
CSV grids with the E3B exporter to check nominal release length, body and translated release volumes
independently. The trace order and IDs match the source grid. An inactive hull cell cannot be
cleared by another observation. A low or missing column provides no new bearing area.
`no_occupied_top` includes the known empty columns. `unknown` counts only those
without an occupied top and with at least one unmeasured active cell.

```bash
python3 -B -m g10_planes.integration.support.entry_export "$survey" "$CE/reach_near.json" "$out/field"
python3 -B -m g10_planes.integration.support.entry_diagnostics --raised "$out/raised/native" --output "$out/raised.json"
```

The first command writes `entry.json` with one terminal record per request, detailed inspection
positions and paths to per-window NPZ counts. A detail retains separate role labels even if a
reference is also the legacy maximum. The diagnostic entrance uses a footprint fully in the
negative-X half and within the archived aperture from −928 to +398 mm in Y. Within it the preferred
inspection subset has clear raw boxes and no strict nominal length exclusion. This subset carries
no IK, stability or motion guarantee. The archive has no qualified field load model. Sweeps stay
`not_evaluated`. Count overlaps between reasons only once when counting rejected requests.

The second command reads an independent completed `run.sh raised` directory. It checks agreement
of direct, automatic, manual and pre-release decisions and reports all six controlled single-cell
mutations. Disable these read-only exports to replay the legacy survey unchanged.

### Offline release screening

Use `selection.ReleaseScreen(model, world_from_container, tcp_from_box)` with
the actual held attachment. Pass it as `screen=` to `selection.select`, or
scope a controlled `Placement.run` with `with screen.catalog(trial.empty, case.wdh):`.
The catalog scope matches the exact snapshot and box size. A changed map cannot
inherit the decision. The separate raised catalog still checks measured support.

The packing solver computes the exact grid bottom before the offline caller
bounds release for each allowed heading. The bound allows 2 mm and 0.02 rad of
TCP error. Unknown geometry, a changed attachment or a different release gap
keeps the window. The check never consumes an IK result. The original recovery
budget and one-scan limit still apply.

Set `enabled=False` to record exclusions while admitting every window to
packing. Omit the screen for the original search. Each item in `screen.records`
covers one query. `raw`, `skipped` and `enumerated` count directed candidates,
while `windows` counts shared footprints. `support_calls` includes cached
contact checks, validator probes and shortlist rechecks. `volume_calls`
includes the release envelope. The counts do not include motion planning.
On the observation-deficit path, `floor_probes` records the exact lower
centers and indices of the shifted floor grid. Its excluded offsets refer
only to that batch. They never change the main grid's IDs or counts.

Use the archived S5 `survey`, `CE` and a fresh `ENTRY_OUT` with
`test_entry_search.py` to replay the eight carryon grids and 39 prepared paths.
Set `G7_ENTRY_RECOVERY=1` for `run.sh recovery` to exercise the opt-in floor
catalog with the private native services.

### Held entry campaign (E5B)

Use a clean Release worktree, isolated localhost DDS domains and fresh output paths as for
`run_acceptance.sh`. The existing two-argument command keeps its geometry-only investigation.
For the new comparison set `domain` to the first of twenty unused domains, between 1 and 212.
Both commands use simulated control feedback. They do not open a production operation.

```bash
"$runroot/run_acceptance.sh" "$out/legacy" "$domain"
PYTHONPATH="$PWD/scripts" python3 -B -m g10_planes.integration.support.audit_outcomes "$out/legacy" > "$out/legacy.csv"
"$runroot/run_entry_acceptance.sh" "$out/candidate" "$((domain+10))"
```

The candidate command enables the pre-contact filter for floor catalogs and retains the measured
optical catalog for elevated surfaces. It runs the frozen fault controls, recovery and seven worlds.
Every planned route is read back from the native certificate requests and responses, including
split carry segments, joint knots, attached geometry, release count, observation time and next query.
`report.json` links each trial to its original evidence. The two extra W offsets of −20 and +20 mm
are separate controlled ground trials. They rebuild the initial load and check it at the original
holding joints before searching. They cannot replace the pickup on a bound trial.

The independent field adapter checks the exact R1948 checkpoint, robot and negative-X aperture
transform. It records fixed held geometry, per-direction or automatic traces, retained candidates,
and separately lowered floor probes. A first geometric target stays visible as
`requires_field_qualification`. The frozen survey lacks calibrated views and mechanical bounds.
No trajectory, execution, field qualification or feedback is inferred for any field target.
The controlled matrix and the field survey have separate denominators. Use `audit_entry --legacy`
from the same Python environment to recheck the old controlled files without rewriting them.

#### Diagnose a carry timeout

1. Start with the trial's `outcome.json`. Use its `record_begin` and `record_end` as a
   half-open range in `world*/native/manifest.json`. For a split carry, match the second
   request in `native/rest/manifest.json` by both `request_id` and `route_digest`, as in
   [check_split](audit_held.py). Check the scene and model before comparing timings.
2. Read the `ValidateRouteV2` response and its [leg result](../../../../src/luggage_msgs/msg/RouteLegResultV2.msg).
   `COLLISION` identifies a forbidden collision. Inspect the sample index and reported
   contact bodies. For `BUDGET_EXCEEDED` during sampling, verification stopped before
   checking `first_invalid_sample`. The remaining samples are unverified. A valid
   `view_certification_late_response` still misses the caller's deadline.
3. Compare `collision_time_ns` with `service_time_ns` to estimate how much service time
   went into collision checks. To identify the geometry under test, inspect the leg's
   `load_state_scenes[load_state_index]`, including `world.octomap.octomap.data`,
   `world.collision_objects` and the attached load. An empty OctoMap still allows
   collision checks against explicit objects and the robot itself.
