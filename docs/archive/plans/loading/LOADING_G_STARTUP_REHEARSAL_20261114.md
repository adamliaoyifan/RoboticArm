# Selected G full-model startup rehearsal — generation 1

Parent LOADING-TOLERANCE-GO-20261113; subtask G-STARTUP-REHEARSAL.
Base/plan revision 2a11274142ac4d55e1c1ef492a8cc7f50b3cb06b;
depends G-DECLARATION-ADMISSION; build79, installed production entry.

## Scope and acceptance

Non-scored deterministic readiness rehearsal; no motion or initialization
permission is issued. Full S20/sensors/panel/ULD/platform, default native2cm,
RGB-D source, explicit occupancy_backend=grid_g; O not launched. Single exclusive
Gazebo domain7, GUI/RViz off, no application/source changes during attempt.
Use the production owned simulation runner (documented selected complete-operation
entry, not the legacy startup shell). Existing readiness driver requires sensor
and six-joint data, exactly one clock publisher, selected lifecycle/initializer
services, actual active-controller reply, full static-world admission and native
planning/execution service availability. Controller watchdog supplies typed CDRs.

Require root STARTUP_READY, readiness READY_ONLY, zero initialization/motion
stages, launch identity/backend grid_g, full-model hash and scene saved; exactly
one actual G owner launch and no O owner process. Startup physical cloud refusal
before declaration is expected WAIT_INITIAL_EMPTY_DECLARATION, not missing-map
permission to initialize. All build79 inputs remain stable. Capture_complete,
sensor snapshot succeeds, owned process teardown succeeds and residuals empty.
One complete attempt suffices for wiring witness; deterministic AND of checks,
not product reliability or latency guarantee. Any missing response/data is
not_evaluated, never pass. 180s runner startup bound, up to600s total rehearsal
budget, fresh folder for each attempt, diagnose preserved failure before retry.
No scored box or seed consumed; no forced retries of controller/plugin failures.

## Command and evidence

scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence docs/status/evidence/loading_tolerance_go/20261114/g_startup_01 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build79/manifest.json --occupancy-backend grid_g

Runner verifies process exclusivity, no prior clock, dependencies, all source
hashes before launch, archives sources, records sensor ring then stops its owned
process group via stop_sim.sh. Inspect manifest.json, readiness/manifest.json,
startup_admission.json, startup/controller_manager and runtime/launch.json;
actual output filenames verified before audit. Record exact command/timings,
revision/dirty state, resolved model/backend/native grid and process tree.

## Dump matrix

Boundary launch->controller: every stage trace/deadline/PID, typed controller
request/reply, logs; failures freeze startup phase. Boundary sensors->readiness:
actual sensor/joint CDR and full static scene, bounded sensor/TF bag ring; failures
retain readiness trace and upstream launch/config. Boundary ingress->G owner:
physical status topic in bag and mapper logs before authorized declaration.
T0 all attempts, T1 all stages; T2 exception/refusal/timeout retains exact stage
and upstream/downstream replies. No per-module continuous dumps. Total4GiB cap,
archive/compress sources, retain attempts and failed logs. Missing artifacts or
unjoinable messages makes evidence incomplete; instrument before rerun. Capture
overhead included in descriptive times, no speedup comparison. Stop owned stack
before ending turn; never stop another agent's sim. No real sensor accuracy claim.

After pass dispatch frozen G floor/floor/stack complete-operation witness,
retaining physical-contact and envelope-coverage verdicts separately.
