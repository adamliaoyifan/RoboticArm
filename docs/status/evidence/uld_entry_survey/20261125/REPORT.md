# Empty-ULD entry survey implementation

Product revision: `27f53afd8b0d52cb816ca23f9f8a2b38dc7e1dc4`.
Implementation and focused offline verification complete. Live coverage, legal
carry witness, single-box, original3, mixed sequence and capacity remain
**not_evaluated**. Historical results and their frozen installs are unchanged.

## Behavior and ownership

Each new empty-ULD session can explicitly select `entry_survey_v1.json`.
The mapping evaluator checks every active voxel of the coherent full-volume
lease. Known occupied counts as known; sensor evidence, authoritative structure,
and independently authorized verified-empty evidence have distinct provenance.
Unknown and legacy declared-free cannot satisfy the gate. No safety margins,
release/support thresholds or unknown collision semantics changed.

The focused Gazebo survey scheduler owns at most four existing aperture-outside
intents, each at most once. Prediction ranks them; actual map evidence determines
gain and completion. One shared 600 s diagnostic cap reserves 120 s for one return
and final capture. Existing shorter native/motion limits remain. Only a named
pre-motion IK refusal may advance; uncertain execution stops. A final complete
capture and successful return are required before Prepare. The policy rejects
reactive ULD view jobs; pickup perception recovery and post-placement views stay
separate. It creates no second map and no new ROS IDL.

The runner archives exact configuration, and survey-only mode stops before box
spawn/Prepare/execute. Five observation capture boundaries and explicit LiDAR
survey auditing cover this route. Audit positive/negative controls distinguish
coverage success from product success and reject invalid prior authority.

## Verification

Fresh detached worktree: `/home/adamliao/.cache/elfin-entry-survey-20261125`.
No inherited product overlay or untracked native-cycle test was copied into it.

- Official production build: 15 packages, exit 0, 87.018 s; clean source and
  no concurrent input changes (`engineering/build01/manifest.json`).
- Installed module/byte checks: 300/300 passed.
- Installed focused tests: 351 passed, zero failures/errors/skips, 27.59 s.
  `G_INGRESS_TEST_MODE=installed` selects the installed driver; PYTHONPATH adds
  only test fixture directories and production tooling after the clean launcher.
- Both installed driver and runner CLI expose survey configuration and
  survey-only flags; their help outputs are retained.
- All commands are in `engineering/verify_installed.sh`; results are in
  `engineering/installed01/`. Source test and audit attempts remain alongside it.

Exact build command, run from the detached worktree:

```bash
scripts/production/build.sh --evidence /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_entry_survey/20261125/engineering/build01
```

Exact installed verification invocation, from the primary workspace:

```bash
bash docs/status/evidence/uld_entry_survey/20261125/engineering/verify_installed.sh /home/adamliao/.cache/elfin-entry-survey-20261125 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_entry_survey/20261125/engineering/installed01
```

A replay must use a fresh output directory. Final installed verification ran once.
Earlier source collection failures (ROS pytest plugin importing unrelated
fixtures; one old installed planning import) are retained, not folded into the
final pass. Explicit fixture paths/plugin isolation corrected the test environment;
source suites reported 202 then 227 passes before final additions. One shell
script-generation command had a Python quoting syntax error before it wrote or
executed tests; corrected generation produced the archived verification script.

## Archived failure provenance

Independent offline reconstruction joins each of the 192 targets to its own
scene, attachment, and native cell pages. All 112 payload/voxel intersections
are unknown-only: 27,044 cell/plane incidences, 1,327 distinct unknown cells,
zero sensor-occupied or structural intersections in this subset. The other80
are not certified full-arm routes. Actual observation may discover occupied
space; this finding does not promise exploration success or a carry witness.
See `provenance/REPORT.md` and its preserved first-attempt correction.

## Prevention and limits

| Demonstrated failure/cost | Prevention in this change | Limit |
|---|---|---|
| Planning uses incompletely observed interior | One full-domain gate before loading; exact unknown keys, identity and final capture | Four outside views may still leave blind spots |
| A recovery loop spends motion without proving coverage | No reactive ULD jobs under this policy; fixed view set/shared deadline; measured gain | Does not optimize future boxes or guarantee reachability |
| Existing capture/judge assumes Prepare and four views | Explicit survey consumer, five snapshots, CLI healthy and named-negative controls | Live sensor/capture performance still unmeasured |
| Geometry analysis reuses a different request's scene | Each request's exact scene/attachment binding and cell-level provenance | Payload-only overlap is not full trajectory validity |

No deployed empty-space record/CAD was invented. If the four views cannot prove
all active cells, the system stops; independent authority or a later explicitly
approved observation design is needed. Full-volume coverage does not mean all
space is free, and does not bypass fresh motion admission.

## Next experimental gate

`PLAN.md` defines the sequence: new frozen runtime/assets and ordinary startup/
capture gates, then one unscored survey-only case. Report actual coverage,
per-view gain, timing and completeness; no success-rate claim from one case.
Only complete survey plus a legal native carry witness permits a new single-box
product contract. This change neither dispatches nor silently starts live work;
no live result or independent release is fabricated.
