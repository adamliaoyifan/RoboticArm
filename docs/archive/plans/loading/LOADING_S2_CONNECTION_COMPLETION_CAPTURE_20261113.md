# S2 native connection completion capture

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-CONNECTION-CAPTURE
- owner: eng/codex/gpt-6
- base_revision: 9f0e64af57d5ce66a3be11eac021dd814b0db2da
- plan_revision: 9f0e64af57d5ce66a3be11eac021dd814b0db2da
- depends_on: S2-ROUTE-BRANCH-DIAG

## Problem and scope

Original full-model case contains2 connection requests with no recorded reply
after a child/outer deadline. NativeSnapshotConnectionPort currently records a
response only in the waiting caller, so returning early loses later completion.
Capture the actual future's terminal response in its completion callback exactly
once, retaining request correlation and the existing parent deadline/cancel
refusal. No response after expiry becomes a planning acceptance or cache hit.
Keep current single-flight guard, exact-path binding, native planner/budgets,
collision margins and perception unchanged. Exceptions must yield a bounded
diagnostic and must not strand the waiting caller. Recorder is already protected
by the preparation node evidence lock. Reuse it; no second log tree or service.

Owned paths: connection.py, its focused tests (including one new completion test
module), nearby planning ownership documentation if changed. No foreign files.
Record/commit exact paths and tests. No G or active-view behavior scope change.

## Acceptance and procedure

Freeze source before each test attempt and archive every failure under the
existing evidence root. Run once per constructed conformance case; AND checks
this finite contract and is not a production reliability rate. Every mechanism
must have >=1 triggered sample, else not_evaluated. Explicit behavioral matrix:

1. Normal terminal reply recorded exactly once and existing validator verdict
   preserved; already-completed future and asynchronous completion both covered.
2. Parent deadline/cancel returns incomplete/no path. Future subsequently replies:
   actual response recorded once with original ID even though caller has returned.
3. Pending future still refuses another native request; no automatic resend,
   cancellation-driven promotion, stale-success adoption or cross-request pairing.
4. Transport exception and recorder exception release the caller, preserve
   diagnosis/log, and never return an admissible path. Deadline behavior remains
   bounded even when response capture is delayed.
5. Actual generated ROS service delayed completion: deadline and cancellation
   cases, exactly1 request/1 eventual typed response per case; worker stops.
   Service delay is a labelled transport fixture, not native planner performance.

Commands after implementation:

```
scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py -q src/luggage_planning/test/test_joint_operation_connection.py src/luggage_planning/test/test_connection_completion.py
```

For actual ROS cases use dedicated domain177/localhost, no simulator/controller,
one executor per fixture, <=3s per RPC/settling wait. Unit suite wall120s. Follow
with existing native endpoint/whole-plan aperture tests at domain175 using
installed native binaries and source Python, then production build/check_install.
All selected tests must pass, sources drift[], worker/native terminal, exact
artifact hashes verified. Missing captures or worker teardown fails acceptance.
Installed/source equality must pass after a coordinated build; use a fresh build
receipt and no code edits during build. This repair does not by itself make the
third stack reachable, complete S2 or certify active-view recovery.

## Dump matrix

| Boundary | T1 | Failure/T2 | Window/cap | Inspection |
|---|---|---|---|---|
| source/test | revision/dirty/source hash/test ID/verdict/time | exact source+patch+pytest output | each attempt32MiB | runner manifest |
| future/ROS | request ID/send/parent return/terminal record | exact typed query/reply or bounded error JSON, sequence/counts | each case4MiB | case JSON/CDR hashes |
| native regression | existing exact scenes/requests/responses | original native replay files/logs | one fixture256MiB | native manifest |
| teardown/install | worker/PID exits/build parity | shutdown/build logs | one attempt32MiB | manifest/check_install |

Retained suite cap512MiB. Keep failures in fresh attempt directories. No whole
Gazebo rerun until outstanding failure capture and route case analysis is usable.
