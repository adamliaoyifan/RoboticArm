# Preserve preselection observation failures before another recovery witness

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-PRESELECTION-CAPTURE
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: 539d415a86462ba6569c8c56dc34ddf4d939d2ed
- depends_on: S2-VIEW-DROPOUT-FIXTURE

## Measured problem and scope

Actual run16 stops before selection at an invalid detection/domain with0cargo
points and two overlapping boxes. Exact post-injection RGB-D is recovered;
96.5465%of bounding-region depth is valid. Missing exact instance/label masks,
consumed cargo cloud and original pre-injection frame prevent root-cause replay.
Its failure_top_domain receipt is also incorrectly counted as a selected pickup.
Do not tune generic perception,association,contact,motion or timing from this sim.

Enable existing ELFIN_AMBIGUITY_CAPTURE only for an explicitly enabled simulation
depth fixture,with a run-owned detector_inputs root. Extend the diagnostic bag
with actual detection/semantic instance+label masks/Yolo/cargo messages. Verify
actual topic names from installed publisher/consumer code,not remembered names.
No second authorization subscriber or new sensor/production behavior.

The fixture evidence owner may read bounded existing detector frame manifests,
pin first anomaly frames by exact stamp from its original/output ring,and keep
up to4unselected tail frames on teardown. Detector events only affect diagnostics,
never injection. Selected,anomaly and tail files share16case slots x2MiB;trace
31MiB plus1MiB metadata reserve =>64MiB retained bound,128MiB transient ring.
Read at most4epochs x first anomaly manifest,64KiB each;no unbounded evidence
tree scan. Missing exact event frame is incomplete,never nearest. Deduplicate
same stamp with independently retained selection/diagnostic references. Selection
has priority while live;diagnostic tails consume only remaining slots at close.
No selected sample stays not_evaluated for recovery even if diagnostics survive.

Audit only actual owner selected-domain receipts (numbered top_domain record,
valid domain);failure/invalid diagnostic domains cannot create a selected sample.
Existing successful/missing selected windows still verify/refuse as before.
Runner verifies anomaly/tail arrays and exact manifest stamp/hash separately;
functional Action result remains independent from optional capture integrity.
Capture missing/truncation is evidence failure,not geometric infeasibility.

## Finite acceptance and procedure

No Gazebo/scored run in this unit. One finite AND conformance matrix,>=1sample
per branch,missing=not_evaluated,0fail/unexpected skip. Tests exercise existing
FrameCapture.write records and real image evidence owner:preselection anomaly
pins exact before/after with no selected event;partial JSON writer retry;evicted
stamp refuses;repeat manifest doesn't duplicate payload;selected+diagnostic same
stamp join same payload;unselected teardown tails bounded,published flag retained;
shared slots/byte/trace bounds explicit;disabled path unchanged. Actual installed
depth callback receives depth and existing detector manifest and writes exact
anomaly evidence. Existing failed-domain receipt plus valid/missing raw inventory
cases prove correct selection accounting. Real runner configuration environment
and bag topics preserve stage inputs without default production changes.

Use production/run.sh + test_source.py for new cases and existing fixture/ROS/
runner/raw-capture/recovery regressions. Preserve exact inputs/outputs and source
copies/JUnit before retest. Build12packages,check_install,repeat same tests on
installed modules and actual installed sensor script;record origins/source byte
equality. Finite retained cap384MiB. Read-only run16 audit must change to
NOT_EVALUATED/selected_count0;do not rewrite its original manifest/audit. Diff
check and closest README/role note/owned commit required. Shared dirty files
remain outside scope. After unit passes,prepare a superseding instrumented live
plan;never rerun the failed single-scored generation or claim root cause yet.

|Boundary|T1|Failure payload/window|Cap|Replay|
|---|---|---|---|---|
|finite fixture/detector|stamp,role,hash,state,count|actual FrameCapture manifest plus exact input/output arrays;one case|2MiB/case,64MiB fixture|focused tests and manifests|
|runner/selection audit|argv/env/topic/receipt identity|fake process boundary actual runner and real typed CDR;one case|16MiB|runner/raw tests|
|source/install|revision,dirty,origin/hash/time|scoped source,exact command/JUnit/log|384MiB total|gate helper/check_install|

No efficiency,physical coverage,real sensor error or recovered complete-operation
claim from these finite diagnostic checks. Active view,G/O,packing strategy and
real ULD remain in the full parent goal.
