# Engineering qualification repair — 2026-11-19

Engineering prerequisites are verified within their stated scopes. Product three-box and mixed-capacity evaluation remain not_evaluated pending independent Claude execution. Whole-project frame migration remains incomplete; no historical verdict was changed.

## Changes and direct observations

- Removed exactly12 unreachable install-production backup prefixes (566MiB), after archiving and verifying5715 file/link members. All5302 active entries remained byte-identical. The archive is retained outside the active prefix; the installation checker now rejects backup prefixes.
- Normalized the GEN4 test role note and preserved its original bytes. Its FAIL_INCOMPLETE verdict remains unchanged; the later67ms RGB association audit is separate.
- Included the existing real hardware executor and vendored control plugin in the isolated Humble production closure. No Jazzy overlay or placeholder; hardware optional includes resolve only when enabled.
- Replaced the control plugin's unbounded parameter future with one30s steady-clock budget and5s read attempts, removed expired pending requests, validated URDF before controller creation and guarded partial-initialization teardown. Production explicitly disables the unrelated vendored gain-parameter patch: effective gain remains0.1.
- Added passive raw joint/FJT/resource/clock/library capture and per-motion dispatch timestamps. MoveIt and FJT UUIDs remain distinct. Diagnostic timing reports support partial runs, union overlapping host intervals, retain raw joint winding and keep ROS/host/trajectory clocks separate. Missing historical intervals are not reconstructed as observations.
- Fixed process-lifetime capture exhaustion: preparation gets256MiB per request with durable monotonic files; driver allocation scales by the declared box count. Failure rings keep a left-edge sample, report memory evictions and retain512MiB across rotation. Capture exhaustion is a separate stop class.
- Updated stale focused fixtures to actual current Atlas profiles, public placement-query seam, real installed readiness module and current G owner reset/lease boundary. Unbound geometry fixtures remain explicitly limited; they do not prove production geometry admission.
- Froze three balanced30-box workloads, seeds0/1/2, five catalog IDs occurring6 times each. Sequence metadata stays with the spawner/evaluation; packing/planning have no sequence_ids consumer.

## Verification

- build05:15 packages, passed, no concurrent source changes. install_final02:273/273. All12 retired IDL exports and definitions absent. Three hardware/prepare show-args probes pass.
- Frozen offline set:557 collected=557 executed, zero failure/error/skip elements;153 subtests passed. Exact identity comparison in offline/identity_verification01.json. Updated timing diagnostic was subsequently verified by timing02.xml and replayed against the archived20261117 three-box run; missing old metrics remain explicit.
- Frame suite:181 parents and548 subtests passed. Baseline50/50. All27 obligations audited in frame/audit27.json. Migration still exits2 with27 pending: stale/incomplete runtime receipts were not refreshed using current hashes. F27 downstream unique association/exclusive O provenance remains unadopted and outside the current direct-observer O route.
- Native motion50/50, frozen observation7/7, O-native11/11, no skips. These are synthetic native fixtures, not whole-model product qualification.
- URDF native-reader official CLI controls9/9, including lost first response, late response, absent service, empty value, wrong type, invalid XML and shutdown. Full production30s absent-service control refuses at30.000069s. These share the actual reader but do not inject faults into a complete Gazebo plugin/controller manager.
- Live full-model non-scored startup02: STARTUP_READY, one attempt35.43s including capture/teardown. Received real joint/clock data, mapped production ign/hardware/joint-command libraries match installation hashes, effective gain0.1, zero residuals. Historical startup root cause below the lost parameter-response boundary remains unproven; finite-read behavior is directly demonstrated.
- Install checker healthy and invalid-Python/backup-prefix negative controls through its official CLI pass. Passive collector official CLI exercised real native UUID arrays and unavailable JointState effort. Nested/overlap/partial/error timing controls pass. Workload replay/mix/budget controls pass. Project skill validates.

## Failed engineering controls preserved

startup01 stopped before product scoring because the newly added metrics collector rejected a nonfinite startup joint value. The complete failure is retained; collector now explicitly encodes unavailable numeric values rather than zeroing or dropping them. startup02 demonstrates one healthy start, not a reliability improvement. build02 copied a Python syntax error despite colcon exit0; later build/install in-memory Python compilation prevents this. Earlier failed fixture/control iterations remain in this directory, never overwritten.

## Case → cause → prevention

| Case | Established cause | Enforced prevention |
|---|---|---|
| startup URDF hang | indefinite future after one read; historical delivery cause unknown | shared bounded reader, pending-request removal, native fault controls, loaded-library identity |
| hardware show-args dependency | eager optional package lookup and omitted production package | lazy include, explicit existing package selection, installed-origin and disabled-path tests |
| build02 invalid Python | copy-only installation does not compile every Python file | build and install in-memory compile gate; official invalid-syntax control |
| startup01 collection failure | ROS nonfinite values passed to strict JSON serializer | explicit nonfinite encoding and real ROS collector control |
| long-workload diagnostics | per-process cap applied to per-request evidence | separate request/declared workload/campaign budgets, durable file tests, explicit capture stop |
| stale frame/tests | old private seams/assets and provenance fixtures no longer match consumers | current public boundary/installed-origin fixtures; preserve unproven runtime obligations |

Prevention is also in .agents/skills/elfin-regression-closure/SKILL.md. Raw evidence and archived prefixes remain under this evidence directory; large archives are filesystem evidence, not product inputs.
