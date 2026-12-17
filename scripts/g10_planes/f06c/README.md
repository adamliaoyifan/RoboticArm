# F06C read-only study session

Use the Release build and four-phase command in G7 VERIFICATION.md, with ID=f06c,
TROOT=PROOT pointing to the clean G6 parent, localhost and an unused domain 169
or 171. The runner reads the archived G6 F03B O label layer, prescan metadata and
test observations. Run in order so the measured CDR sizes and initial service
graph survive into perf and rollback. From an output directory run
`bash replay.sh intent` to verify hashes and rescore archived boundary comparisons.
The unit rehearsal additionally supports `bash replay.sh intent inject` to corrupt
one expected rejection and verify detection of a doubled latency.

## Owner API

The acquisition owner supplies StudySession with a local current snapshot getter,
a blocking recapture function, a nonblocking submit function returning a waiter,
a ROS clock and a monotonic timeout. No external caller supplies these ports.
Only begin after admitting a unique observation. The grid is XYZ, measured masks
are row-major YX bytes with no hole filling. A source adapter must call invalidate
on loss, cancellation, disconnection or reset, including transient losses.
Reconnection requires begin and fresh selection. Never rebind an old session.

Local clients get a copy through read, then use select and confirm. The first
confirmation consumes its token before entering recapture. Concurrent duplicates
return IN_PROGRESS, later duplicates return REPLAY with the same summary.
Conflicts cannot enter acquisition. The observation owner must verify continuity,
stationarity and age before returning Recapture. Dispatch uses the internal
PrepareStudy request and only accepts StudyResult. Waits release the session lock.
A timeout or identity change discards stale work even if the adapter returns late.

The isolated test harness alone registers ROS endpoints. It spawns a session owner
and a counting endpoint and restarts them between the two client exercises. It
never invokes a planner. The graph check compares passive discovery of identical
nodes on the empty domain and the installed legacy definitions. The performance
reference uses a GetParameters echo with matched selection/response CDR lengths.
Reported peak RSS is diagnostic only on kernels lacking cgroup v2 memory.peak.

The frozen view requires positive source and restored revisions, a canonical
observer or grid epoch, lowercase SHA256 values and a finite rigid transform.
Confirmation time must be at least both initial observation and startup joint
timestamps. New detection and joint samples must strictly advance past all
three boundaries, including when a clock rollback repeats a joint sample.
