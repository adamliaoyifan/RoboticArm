# G9 startup-view goal repair and acceptance preparation

## Scope and ownership

User authorizes verify actual g8 defects, repair/optimize them, then dispatch
new read-only Claude acceptance. Parent PACKING-SEARCH-20261119; implementation
G9-VIEW generation1, eng/codex/gpt-6, base d4c92b1b. Preserve unrelated dirty
bytes and all historical verdicts. Follow existing regression-closure skill.
Receipt-counter analysis is an independent read-only unit; the implementation
owner retains integration, tests and closure. Final EVAL generation9 owner is
test/claude/glm-5.3, dependent on passing G9-VIEW and a new exact freeze.

## Measurements before behavior change

Archive dirty state and commands. Decode exact g6/g8 seed, camera target,
IK response, MoveGroup goal, scene, runtime URDF/SRDF and parameters. Compare
original and limit-legal equivalent windings with native FK/collision/OMPL
plan-only controls, one call per matrix cell under10s existing planner budget.
This is an isolated native diagnostic, no controllers/Gazebo/scored samples.
Record endpoint legality, FK residual, full-arm collisions, planner outcome,
time and path travel; every refusal retains input/output/logs. Distinguish
historical reproducibility from a different native connector's mechanism
control. Missing parameters or scene identities mean not_evaluated.

## Repair constraints

Fix only demonstrated defects at startup camera-intent to driver-goal boundary.
Use active expanded robot limits/identity, not hardcoded +/-pi or named old
vectors. If legal equivalent representatives reduce unnecessary coordinate
travel, select deterministically near the measured seed; preserve full-arm
guarded MoveGroup admission and existing action/retry budgets. Selection is
not path approval. Reject malformed states/limits/models before motion, and
record input/selected targets, winding changes and timing. Never resend an
ambiguous execution. No new views, product actions, packing geometry/margins,
unknown/free policy, search strategy or LiDAR integration policy change.
Diagnose optical counters separately; change them only for a proven producer
or consumer bug, never to manufacture sensor benefit.

## Offline and non-scored verification

Driver-boundary controls: both archived winding branches; shuffled joints;
missing/duplicate/nonfinite/mismatched-length states; bounded joints without
legal alternative; limit-edge seeds; changed model identity; guarded route
refusal; timeout/partial/unknown action retains existing terminal behavior.
All applicable tests execute once, zero fail/error/skip; failures are retained
and repaired before final pass. Run native positive and collision negative
controls through actual service with archived model/tool geometry. Build
production closure exit0, no concurrent changes; installed affected suite and
check_install require all entries pass (exact measured counts in final plan).
Qualify real startup/view wiring non-scored within600 wall seconds plus90
cleanup, zero boxes; capture goal/result/scene/IK/timings/view O evidence and
teardown. Do not claim population reliability from one witness.

## Next acceptance

Only after implementation/offline/native/wiring closure: archive source and
dirty bytes, build receipt, dependencies, exact commands, hashes, immutable
contract/control and resource budgets into a new evidence root. New evaluator
uses rehearsal -> coverage1 full cycle -> fresh original3, original3 only if
coverage1 product AND applicable capture pass. No scored retries/edits;
mixed sequence/capacity/deployment geometry are outside this task. Frozen plan
must name exact counts, limits, stage applicability and artifact commands.
Use existing2GiB cache,64GiB/case128GiB campaign,20GiB disk reserve and native
double-buffer RAM accounting. Actual fused prepare-map/native performance and
optical contribution require samples; otherwise explicit not_evaluated.

## Outputs and completion

Evidence docs/status/evidence/g9_view_repair/20261120/: measured comparison,
native calls, offline/build/install/wiring records, cause-prevention ledger,
REPORT/summary/manifest, role note and source commit. Completed implementation
must close via agent_complete before dispatch; verify Claude task resolves
ready. Historical g8 blocked remains unchanged.
