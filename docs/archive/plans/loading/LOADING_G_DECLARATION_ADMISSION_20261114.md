# G declaration-only lifecycle admission — generation 1

Parent LOADING-TOLERANCE-GO-20261113; subtask G-DECLARATION-ADMISSION.
Base/plan revision bb3dc441c207985bcb711d27c0b8a9d8829cef7c; depends G-PRODUCTION-WIRING.

## Requirement and scope

Correct G treating an authorized initial condition as an expiring sensor frame.
Prior paired evidence: g_production_wiring/declaration_age_comparison.json;
O accepts declaration-only at 1.001/5 seconds, G refuses. This supersedes the
old empty-initialization component test's age expectation, not its initialization
transaction contract. Preserve declaration timestamp, provenance, epoch/config/
geometry/validity checks. Clock reversal refuses. Once measured updates exist,
actual acquisition time and the unchanged 1000 ms fixture limit govern admission.
No perception, fusion, collision margin, production age threshold or planning
ranking change. G full-model execution remains a separate required next task.

## Acceptance and procedure

Finite deterministic matrix: G capture and pin_reference, pure declaration and
one actual acquisition, ages -1, 0, 500000000, 1000000000, 1000000001 and 5000000000
nanoseconds. Every case has an expected verdict: negative always refuses;
nonnegative declaration admits; measured admits iff age <= 1000000000. All
handles release; accepted full captures retain original initialization stamp and
actual acquisition stamp/time basis. Existing reset, identity/config/source,
validity and initializer tests must pass unchanged except old declaration-age
expectation. One run per case per source/installation; AND of deterministic
contract cases, not a statistical reliability or speedup claim. Minimum one
sample each; missing case is not_evaluated and cannot pass component acceptance.

Run previous selected wiring regression runner copied into this evidence root,
retaining its exact test list and installed-package preloading. Freeze runner
before first attempt. Source source01 then build79 then installed installed01;
repairs retain failed attempts and use new names. Expected zero failures/errors/
skips for all collected tests. Run paired O/G probe again into this new evidence
root, all ten declaration cases expected admitted and released, no fake stamp
renewal. O replies are typed fixtures, G owner/query callbacks are real; this is
not a physical sensor or native O server experiment.

Commands (prefix scripts/production/run.sh /usr/bin/python3):
- docs/status/evidence/loading_tolerance_go/20261114/g_declaration_admission/run_tests.py source source01
- scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261114/build79 (direct shell)
- docs/status/evidence/loading_tolerance_go/20261114/g_declaration_admission/run_tests.py installed installed01
- docs/status/evidence/loading_tolerance_go/20261114/g_declaration_admission/probe_declaration_age.py
- docs/status/evidence/loading_tolerance_go/20261114/g_declaration_admission/qualify.py

Exact owned bytes must match installed runtime; all build inputs stable. Preserve
foreign dirty files and commit only owned changes after qualification.

## Evidence and dump matrix

Root docs/status/evidence/loading_tolerance_go/20261114/g_declaration_admission/.
T0 baseline/revision/dirty files, runner/environment/origins, timings, JUnit and
build receipts. T1 each declared/measured age and entrypoint with verdict, source
identity/timestamps and release count. Boundary initializer->summary->reader:
any exception/assertion triggers retained generated request/response CDRs, exact
fixture and production source, clock/age and full traceback. Window one complete
capture/reference transaction and prerequisite initializer/acquisition. Replay
with runner into fresh attempt directory. Retain failures, no overwrite. Bounded
128 MiB per attempt and 2 GiB total; compressed source archive. Missing CDR or
case receipt is incomplete evidence. Tests include capture overhead; no latency
claim. No Gazebo or controller launched; isolated node fixtures own teardown.

After commit: selected G full-model startup rehearsal, then frozen three-box
floor/floor/stack regression; remaining parent work is not closed here.
