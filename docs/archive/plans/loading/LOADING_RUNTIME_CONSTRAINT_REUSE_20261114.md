# Reuse an original motion plan when current map constraints are no stronger

Parent LOADING-TOLERANCE-GO-20261113; subtask RUNTIME-CONSTRAINT-REUSE;
base/plan revision f0629629893f3d4a67121f190e696daec13b208b;
depends G-PINNED-RETENTION; generation1.

## Measured need and decision

Full-model03 preserved21complete G snapshots with0query errors. Initial2->24
adds343blocked cells and changes89surface columns, so revalidation is necessary.
Seven later changed comparisons alter1..4cells each, add0blocked cells and change
0surface columns. Native suffix at73 passes both remaining legs;73->90 changes
one occupied cell to unknown, both blocked, yet raw equality rejects the already
valid suffix. Exact snapshots/diffs/native replies live in g_full_model_03.

User's accepted tolerance objective is to keep an original valid plan when new
information does not invalidate it, without simulation-specific perception tuning
or arbitrary small-error thresholds. This repair supplies an exact constraint
proof; it does not infer real accuracy or change collision/unknown/support gates.

## Contract and implementation boundary

Introduce a focused pure map comparison for complete admitted MapSnapshots.
Require identical native grid resolution/origin/dimensions, active mask, and all
surface fields already used by same_planning_content (floor/ceiling/resolution/
origin/state/surface_z). Reject malformed/partial grids. For active cells, current
FREE must include every previously FREE cell. Thus UNKNOWN and OCCUPIED remain
blocked; transitions between them preserve collision geometry, transitions to
observed FREE can remove obstacles, and FREE->UNKNOWN/OCCUPIED refuses reuse.

blocked_volume_runs merges only vertical runs, never bridges free gaps. Current
blocked volume is then a subset of checked volume; fixed nonnegative collision
padding preserves containment. Unchanged entire surface conservatively retains
all placement/support constraints; no target-region approximation needed here.
Do not change generic exact equality used for other consumers. In runtime
source_current, separately record exact equality and constraint relation; preserve
source progression/epoch/config/generation checks, static-world equality, original
observation/actual attachment and certificate checks. No stamp refresh, source
hash relabeling, new target, trajectory regeneration or automatic loaded retry.

Native suffix validation remains mandatory before submission. The new relation
may keep an existing stricter checked scene/current proof valid across equal or
weaker observations before/after validation; it never creates a collision
certificate from a map comparison alone. Nonadmitted source, stronger map, changed
support or static world still uses existing refusal/full-revalidation behavior.

## Finite acceptance

- All9old/new voxel-state pairs on both O/G-shaped common snapshots, unchanged
surface: only transitions losing previously known FREE refuse; the rest admit
constraint relation. Exact equality remains false for different bytes. Validate
source admission separately in real OperationRuntimePorts.source_current.
- Negative grid resolution/origin/shape/active mask, malformed arrays/state codes,
surface state/height/floor/ceiling/origin/resolution changes refuse. At least1case
for each named field. Unknown is never changed to free by the helper.
- Analytical run geometry: for every admitted transition fixture, construct
actual blocked_volume_runs with unchanged0/.02m lateral padding and0/.01m vertical
padding; every current inflated AABB must be covered by corresponding prior
vertical-run AABB. Include splitting/deletion, inactive hull and clipped top.
Use integer-cell fixtures/known algebra, no random pass-only comparison.
- Replay every captured g_full_model_03 current-source comparison: initial2->24
must refuse; all7later changed pairs must classify equal/weaker with no added
blocked cells and unchanged surface. Preserve original verdicts. No claim of a
new successful execution or speedup from replay.
- Real runtime port tests: accepted equal/weaker map leaves original plan,
last checked source and timestamps untouched, retryable_change false, comparison
evidence names relation/hashes/counts; new blocked, source/reset/config, world,
attachment/observation and support failures still refuse. Both backends covered
via common snapshots plus existing native O/G snapshot/lifecycle tests.
- Existing motion/revalidation behavioral gates keep native validation mandatory:
failed/absent certificate, new obstacle or stale source cannot submit motion;
no effect is issued by pure comparison. Include suitable non-skipped tests in
frozen runner; any environment-required native gate must be explicitly provisioned
before invoking it, never count a skip as coverage.
- Source and installed focused+shared regressions pass with0failures/errors/skips.
One run per deterministic case in each mode, minimum1each; missing is
not_evaluated. AND of contract cases only, not per-box reliability/SLA.

## Procedure and evidence

Claim before edits; inspect current runtime/native tests and preserve foreign
changes. Separate comparison ownership from runtime wiring; do not extend god
nodes or alter perception. Update closest architecture and focused tests. Freeze
exact test list/fixture manifest before first run under
 docs/status/evidence/loading_tolerance_go/20261114/runtime_constraint_reuse/.
Commands through scripts/production/run.sh /usr/bin/python3:
 run_tests.py source source01; run_tests.py installed installed01; replay_maps.py;
 qualify.py. Build shell: scripts/production/build.sh --evidence
 docs/status/evidence/loading_tolerance_go/20261114/build82 (verify fresh path).
Owned runtime source/install bytes identical, all build inputs stable; exact owned
commit only. Source fixtures/source archive, JUnit, origins, timing, hashes,
dirty baseline and postcommit stability required.

T0 per attempt revision/config/input/backend/commands/results/timing. T1 checked
and current identities, exact state/active/surface hashes, relation and transition
counts, native-call/effect sequence. T2 on refusal/assertion: full original common
snapshot bytes/surface/source record or generated CDRs, prior/current scenes,
fixture and production sources, native receipt and traceback. One comparison or
one attempted leg plus upstream binding; no continuous module dumps. Captured
replay originals remain read-only. Max256MiB/case,2GiB/component; compress, retain
failures, fresh attempt names. Missing or unjoinable evidence requires capture
repair before rerun. Pure tests no Gazebo. No new performance claim.

After commit: G-FULL-MODEL generation4 at new revision/build, same frozen actual
three-box profile/full static world/current Atlas, physical-contact and envelope
verdicts separate. Other parent work remains active; this does not complete task
tolerance for every geometry change, compact/deep-first policy or real baseline.
