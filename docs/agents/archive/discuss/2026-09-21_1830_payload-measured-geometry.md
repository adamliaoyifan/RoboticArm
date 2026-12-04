# 2026-09-21 -- PAYLOAD-GEOM measured geometry on the box instance

- status: open
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: REAL-SCENARIO-20260920
- subtask: PAYLOAD-GEOM
- depends_on: none
- revision: dbc751f8 (dirty: MOTION-OCC wave in flight)
- generation: 1
- plan_revision: n/a (user-directed, plan in session)
- dispatch_ready: yes

## Post -- reviews/user -- 2026-09-21 18:30 -- user -> claude/glm-5.3

Closed-loop review found the box size has three divergent sources on the
chain: selector uses perception-measured dims, motion_planner_node occupancy
FK re-sweep uses static node params (0.55x0.40x0.25), and the MoveIt attached
`pickup_box` geometry uses the spawner GT/catalog size (via
`/luggage/current_box` -> vacuum_controller -> backend).

User rule for this task: chain modules (perception/planning/motion) must not
access privileged (GT/spawn) information. Privileged info is allowed only
for sim eval scoring, placement-point computation, GT generation, sim
physics backends, and eval fixtures. No new long message chains: sizes ride
the existing box-instance channel.

## Pointers

- Plan: session plan (claude/glm-5.3, 2026-09-21), mirrored in role note
- `docs/architecture/privilege_boundary.md` (added by this task)
- Overlaps MOTION-OCC claimed files: `motion_planner_node.py`,
  `place_smoke_driver.py`. This task does NOT close MOTION-OCC or OCC-1 and
  does not alter their occupancy-selection logic.

## Open

- Backfill measured geometry onto `/luggage/current_box` via a new
  `sync_detected_pickup_box` service (CAS on generation); move GT fields
  behind the `GetCurrentBox` pull service; vacuum attach MoveIt geometry and
  motion_planner occupancy payload consume measured only.

## Claim -- eng/claude -- 2026-09-21 18:32 -- claude/glm-5.3

- started_at: 2026-09-21T18:32:00+08:00
- claimed_generation: 1
- claimed_plan_revision: n/a (user-directed execution on a dirty tree,
  same precedent as the MOTION-OCC claim in
  2026-09-20_1538_motion-occ-place-paths.md)
- claimed_dependencies: none

## Reply -- eng/claude -- 2026-09-21 19:40 -- claude/glm-5.3

Implemented; normative boundary in `docs/architecture/privilege_boundary.md`.

A0 (per-package; `test_ros_message_adapters.py` has a basename clash
between luggage_planning and luggage_perception test dirs, pre-existing —
do not collect both in one pytest run): luggage_planning+luggage_gazebo
587 passed, perception tracker 18, luggage_packing 100.

Non-scored rehearsal `/tmp/rehearsal_payload_sync` (motion_occ n=1,
exclusive sim, teardown residual 0):

- spawner log: `sync_detected_pickup_box: measured 0.507x0.360x0.247 onto
  pickup_box_0001_carryon (gen 2)` after `(no measured geometry yet)`;
- vacuum controller log: `current_box ... measured=0.507x0.360x0.247 gen=2`
  then attach succeeded (measured-only policy active);
- boundary `dumps/boundaries/0007_transit.json`: `payload_source:
  current_box_measured`, `payload_wdh [0.5072, 0.3596, 0.2472]`;
- suite: `payload_measured: true`, `capture_complete: true`,
  `clock_publishers: 1`.

Trial 0 failed `PLACE_PLAN_transit` MoveGroup 99999 — the same
MOTION-OCC open failure mode (their 2026-09-20_2032 run), at MoveIt
planning, not at the occupancy sweep; PAYLOAD-GEOM does not change that
root cause and MOTION-OCC stays open with cursor.

Place-only fixture loop: **NOT verified — blocked by a pre-existing
defect, not by PAYLOAD-GEOM.** `place_only_run.sh --mode dry-run --cases
P0` (`/tmp/rehearsal_fixture_sync`) fails at ComputePlacement before
`_setup_carry` ever runs:
`DETECT_FULL_GEOMETRY_REQUIRED: needs height_source=MEASURED_SUPPORT; got
height_valid=True height_source=2`. The `source != 1` gate landed in
870c1ff (in HEAD, before the dirty wave); the fixture's
`perfect_descriptor_fields` declares `height_source: 2
(CONFIGURED_SUPPORT)` by design (`place_only_fixture.py:776`). The
fixture/placement contract needs an owner decision (fixture exemption vs
fixture declares MEASURED); filed as Q-20260921-2. PAYLOAD-GEOM's fixture
sync+attach code path is instead exercised end-to-end by the motion_occ
rehearsal above (same `sync_pickup_geometry` + measured-only attach
helpers).
