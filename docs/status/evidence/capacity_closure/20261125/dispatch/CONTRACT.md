# Current-policy capacity acceptance, generation 2

The user authorized implementation and closed-loop capacity measurement. This
contract certifies product `55b1f13f6` (use the full SHA in the bundle), implementing
plan `a81292da4e54801e6b173a2f5529101558345f89`. The evaluator is
`test/claude-code/glm-5.3`; independent release belongs to `reviews`, not the
implementer or evaluator. No runtime, test, profile, threshold, frozen input or
release-file editing by the evaluator. File-based dispatch is not proof a CLI
has started.

## Scope and ledger

Engineering generation 1 ran exactly one fresh coverage1 on c77576f1:
FULL_CYCLE_PASS, capture complete, zero residuals, 7054/7054 unchanged. It did
not enable the optional independent physical-reference collector. Its native
timing archive lacks one Atlas caller terminal. Keep this finite engineering
witness and its partial diagnostic verdict; it does not certify generation 2.

Generation 2 adds unique IK wire IDs and caller-terminal evidence, plus robust
historical timing joins and matching CLI help. No planning geometry, safety
margin, solver budget, map semantics or candidate ranking was changed by those
diagnostic repairs. Its prospective allowance is coverage1 + original3 + three
30-box prefixes = at most 94 product units. Same-generation scored retries: 0.
Do not restart failed cases, skip a failed box, or overwrite output directories.

Independent startup/rehearsal is not a product sample. Run the frozen rehearsal
coordinator once (900s total, 90s cleanup reserve; its existing bounded startup
policy governs attempts). A pre-product startup failure consumes no product
box and requires a recorded new startup authorization before another invocation;
it is not a capacity result. Historical FAIL/not_evaluated records stand.

## E0: identity and offline audit

Read `dispatch_bundle.json`; use only its absolute commands and workspace.
Run `commands.verify` and `commands.install`; require exit0, zero frozen drift,
clean isolated worktree, install300/300, zero failures. Independently verify
`engineering/g2/installed01/{collected.json,tests.xml,execution.json}`: exactly
395 collected/executed case IDs, failures/errors/skips0, 143 product modules
all from the isolated install. Engineering source controls29, native safety3,
native IK1 and official CLI gate controls14 are scoped supporting evidence;
verify their JUnit/logs and stored inputs. Do not copy their numbers into a new
claim of having rerun them. A reviewer may request a new explicitly budgeted
offline run if identity or scope is insufficient.

Write independent `claude_eval_g2/offline_audit.json` with `passed`,
`bundle_sha256`, exact inspected artifact hashes, collection/execution set
comparison and any defects. Success requires observed v2 partial-map admission
with unknown retained, all-unknown refusal, old v1 strictness, return failure
not counted complete, unknown/full-arm/new-obstacle refusal controls, unique
IK IDs, timeout caller evidence without invented native response, and the
healthy/negative report and dispatch controls. Do not weaken a failed assertion.

## E1: fresh rehearsal and independent release

Run `commands.rehearsal` after E0; require STARTUP_READY, scored_units0,
start_authorized=false, capture_complete=true, missing=[], residuals_after=[].
Preserve every startup attempt and its timings. Submit E0 and rehearsal to
reviews. `reviews_live_release.json` must be written independently and bind:

- authority_role=reviews, live_authorized=true,
  independent_of_implementation=true, evaluator_may_issue_release=false;
- scope=current-policy-capacity-g2; full product revision and bundle SHA256;
- offline_audit `{path,sha256}` of the independent passed audit;
- rehearsal_sha256, rehearsal_identity_sha256,
  rehearsal_manifest_sha256 for the exact newly completed rehearsal.

Run `commands.live_check` and require exit0. The evaluator never manufactures
these fields as an actual release. Synthetic control releases live only under
the explicitly marked engineering control fixture directory.

## E2–E4: serial functional gates and capacity

| Phase | Workload, repetition | Required observation / decision |
|---|---|---|
| E2 | coverage1, one world, one box, once | FULL_CYCLE_PASS, physical attach/release confirmed, full retreat/post-observation/return, one complete cycle, complete reference/selected-input/LiDAR/runtime evidence and timing |
| E3 | original3, fresh world, existing three-mode workload, once | THREE_BOX_PASS, exactly3 complete cycles, same ULD/map epoch across boxes, prior placed boxes persist; all E2 obligations per box |
| E4 | seed0/1/2, three fresh worlds, up to30 each, each sequence once | Report attempted and completed prefix for every seed. Preserve scene and boxes within seed. A legal observation/search/no-admission stop finishes that seed; execution/ownership/capture/resource fault halts campaign and leaves remaining seeds not_evaluated |

After release run `commands.main`; its owner launches E2 then E3 and stops on
either product gate failure. Audit original3 through `case_gate.py --bundle
<bundle> --case original3 --audit-only` before E4. Run `commands.capacity` only
after main PASS and the resource checkpoint below. Each next-case gate audits
its predecessor; final seed2 must also be audited. Always run
`commands.capacity_report` after a started capacity campaign, including failures;
its FAIL and missing cases are meaningful and must be retained. Audit every
attempted case even if no successor launches.

Both single1/1 and original3 3/3 are finite functional AND gates. No per-unit
population success probability is specified or estimated: these samples cannot
establish reliability. One failure prevents the functional gate from passing.
Capacity seeds do not require30 successes: report min/median/observed maximum of
three measured prefixes only when all three are evaluable. Reaching30 means
at least30 for that sequence under this policy; never “ULD full” or physical max.

## Fixed inputs and exclusions

One empty-ULD entry survey per case: v2, at most4 views,600s shared budget with
120s return reserve. Partial measured map may enter Prepare; unknown remains
blocked in every actual safety consumer. RGB-D+LiDAR explicitly enabled. No
verified-empty declaration, no model/CAD to free, no sensor mutation, no
automatic carry-failure exploration. At most the existing3 post-place views.
No changes to clearance, release height, support ratios or envelope inflation.

Profiles inherit the current working runtime; only spawner workloads vary.
Original3 repeats carryon using its existing task modes. Seeds retain the
previous declared30-entry mixed-size sequences and per-seed catalogs. Future
sequence/catalog/physical GT stays in spawner and offline evaluation only.
Planning receives the current measured box. Confirm the launch-resolved
sources, model/tool/scene identities and actual measurements, not only YAML.

## Timing and diagnosis, every attempted box

Export `audits/<case>/boxes/{boxes.jsonl,boxes.csv,summary.json}` and timing.json.
Require contiguous box IDs and exact task/request/plan/execution/map joins;
completed count increments only after return. Separate confirmed placed boxes
from full cycles; unknown placement after a fault is not zero placed boxes.

Required measured intervals: preparation, execution, return, full box cycle,
first certified solution and improvement window when a solution exists; map,
contact/proposal, geometry/scenes, admission, native IK/local/connection,
time parameterization, certification and execution-stage/motion intervals.
Record planned trajectory duration vs measured dispatch-to-terminal duration,
RTF/process memory/disk and retained evidence bytes. Record each candidate and
branch's actual terminal/cap/deadline/not-tried identity, avoiding slot-count
duplication. Sum unions in the same clock; report unattributed time explicitly.

Minimum sample rule is1 for every reported category; absent paths are
not_evaluated, never0. A timed-out caller has its measured interval, while a
missing late native completion remains not_evaluated. A missing caller terminal
or ambiguous join makes timing partial and blocks the next case. Controller
limit settings come from frozen configuration; trajectory timing alone cannot
prove their effective values. Retry/P1 mechanisms not exercised stay
not_evaluated even if the box succeeds. No unmeasured latency target is added.

Keep original CDR requests/scenes, plan and execution journals, selected sensor
inputs, bounded failure windows, actual physical reference poses and final layout.
Reconstruct geometry only from each request's own scene/transform. For any
failure preserve its first failing boundary and raw consumers before teardown;
do not rerun to obtain a nicer result. The historical .02m floor voxel upper
face is not proof of a .02m physical obstacle.

## Resource checkpoints and stopping

Memory admission: MemAvailable≥20GiB; snapshot cache2GiB, required topics retained.
Coverage1/original3 disk cap64GiB each. Capacity case cap128GiB, campaign384GiB,
free disk at case start≥case cap+20GiB. These are experimental resource bounds,
not performance goals. Keep driver timeout computed from entry600s plus
2100s/box (existing prepare/execute/recovery bounds); owner adds1200s for
startup/audit/cleanup. Do not lower nested collector lifetimes below the parent.

Before capacity, measure both successful main cases' disk and memory peaks;
record per-box retained bytes and projected30-box storage. Compare with known
child ceilings: preparation256MiB/request (recovery may add requests),
driver256MiB/box, execution128MiB/journal, metrics32GiB/multibox,
physics reference1GiB+256MiB metadata, plus acquisition and snapshot storage.
Reference lifetime follows driver+60s, phase pair limits reset by phase.
Require measured projection≤128GiB and actual current free reserve≥148GiB.
If this cannot be shown, capacity stays not_evaluated pending resource work;
do not spend a seed to discover a known insufficient allowance.

During a case inspect current owner status and resource traces at least every60s.
At the10th completed box preserve a read-only checkpoint (cycle/map/bytes/RTF/
peak memory), then continue the same process. If case/campaign cap is reached,
atomically set that owner's control JSON state=stop with its unchanged
campaign_id; only the owner signals its child. No external process kills or
second Gazebo. Preserve resource stops separately from capacity stops.

Final report has separate task execution, identity/capture, mechanism, product,
capacity and timing verdicts, immutable failure pointers, counts for every
attempt, unentered phases and zero-residual verification. All changed judges
and frozen inputs bind to this generation; no retroactive rewrite of older runs.
