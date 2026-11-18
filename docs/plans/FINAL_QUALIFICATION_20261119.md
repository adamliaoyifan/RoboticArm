# Final qualification and bounded mixed-capacity exploration

User-approved plan, 2026-11-19. Parent POST-REFACTOR-ACCEPTANCE-20261118;
engineering subtask FINAL-QUALIFICATION-REPAIR, generation1; base bf187624.
Engineering owner codex/gpt-6. Independent evaluator claude/glm-5.3,
cli claude-code, via the existing file mailbox, never an assumed live RPC.

## Sequence and invariants

1. Inventory, archive and remove only unreachable install-production backup
   prefixes. Preserve active install hashes and import resolution.
2. Repair current test-note formatting without rewriting archived verdicts.
3. Resolve the real hardware executor from its existing deployment source,
   using Humble on this host; no Jazzy/Humble overlay mixing or placeholder.
   Optional disabled hardware paths must not eagerly resolve that package.
4. Repair the unbounded URDF parameter future, preserve active controller
   semantics, install and prove the actual loaded plugin. Bound each read by
   5s and discovery plus reads by30s. Record retries and terminal reason;
   reject invalid URDF and shutdown without creating a controller manager.
5. Audit all27 frame obligations against current consumers. Real serialized
   consumer behavior proves runtime adoption; retired legacy interfaces need
   current installation isolation evidence. Never fill missing facts or erase
   obligations to make a migration gate green.
6. Complete capture/timing and official-CLI controls, build, freeze, then
   dispatch read-only qualification. No packing policy, clearance, support,
   velocity/acceleration, extra observation-motion or future-size-prior change.

History is immutable: GEN4 remains FAIL_INCOMPLETE. The separate new67ms RGB
association audit does not revise it. All unrelated initial dirty bytes are
archived in engineering/initial_* and must remain unchanged.

## Engineering gates

- bash scripts/check_agent_contract.sh: exit0, no current violations.
- Production build: exit0, stable source keyset/bytes, no concurrent changes.
  check_install.py: all declared checks pass; preserve independent expected
  check set and source/install/native-library hashes (do not freeze an old count).
- Hardware: installed real executor origin, show-args of hardware_pick,
  hardware_packing and prepare; real launch construction with executor enabled
  against a fake CPS boundary, disabled path without hardware package,
  single FJT owner, accepted/rejected/cancelled/completed results. No real motion.
- URDF actual plugin controls: healthy, first request lost then recovery,
  delayed reply, absent service, empty parameter, wrong type, invalid XML and
  shutdown. One case each; require expected named outcome, bounded elapsed
  time and zero controller-manager creation on invalid input. No spelling tests.
- Frame baseline: existing50 geometry cases all pass. Audit all27 rows, emit
  valid current-hash runtime or legacy-isolation receipts only after observing
  their actual boundaries. Every declared check needs healthy/negative consumer
  coverage. Migration exit0 requires no pending rows; otherwise report exit2
  and actual pending rows, never whole-project PASS.
- Timing: controlled nested/overlapping/error intervals, observed vs planned
  vs simulated clocks, absent stage and timeout controls; no double counting.
- Workloads: same seed reproduces sequence, seeds differ, five catalog ids
  each occur6 times, cap30 agrees across profile/driver/deadline/manifest,
  generator metadata never supplies product detection or occupancy.
- Changed runner/judge: healthy and each repaired negative invariant through
  official CLI using scripts/validation/gate_controls.py; check exact verdict,
  exit status and named failure. Retain all failed controls.
- Frozen offline suite: collect independent nodeid set before executing;
  executed set equals collected set, zero failures/errors/skips/nested failures.
  Separate parent/subtest accounting; no historical515-count assumption.

## Timing and capture

Reuse existing StageTimings and execution journals, no new ROS IDL. Bind run,
box, request/candidate/branch, map, grasp, plan and FJT goal identity.

Preparation records map read, generation/ranking/admission, grasp binding,
IK, local search, global connection, collision checks, trajectory processing,
recertification and retries. Execution records planned trajectory duration,
controller acceptance/feedback/result, carry/insertion/retreat/return, attach,
release, views, map convergence and waits. Preserve raw named-joint winding,
limits, resource usage and real-time factor. An unused optimizer is explicitly
not_invoked. No latency target or success-rate improvement is invented.

Union monotonic intervals; report overlap and unassigned wall time. Keep ROS
time, host time and trajectory time separate. Analyze historical large J6 travel
without changing winding or limits by assumption.

| Boundary | T1 every case | T2 on failure | Replay/inspection |
|---|---|---|---|
| sensors/joins | stamp/frame/instance/generation/TF/drop/join ids | selected raw RGB/depth/info/mask/cloud and consumed TF | suction_input_evidence.py audit of archived selection |
| map/candidates | map hash, counts, candidate/branch outcomes | consumed O lease, geometry, envelopes, candidates | production packing diagnosis with frozen source archive |
| native planning | request/response id, deadline, stage intervals, result | exact scene, query, native request/response, trajectory | existing native boundary replay/inspection |
| execution/attachment | FJT lifecycle, full joint trace, physical state | original action CDR, feedback/result, exact native snapshots, both CLI streams | compare plan/actual; native attachment inspection |
| startup | parameter discovery/send/reply/parse/create chronology | plugin logs and loaded-library identity, typed readiness response | actual plugin fault controls and rehearsal manifests |

Sensor window at least10s before and5s after trigger, existing512MiB RAM cap;
retain selected acquisition and stage snapshots independently of ring eviction.
Capture-health must establish actual window coverage and zero missing required
inputs before scoring; if insufficient, repair capture before another attempt.
RGB nearest already retained frame within inclusive67,000,000ns, earlier tie;
preserve bytes/stamp/signed offset. Other exact acquisition joins unchanged.

Storage: three-box8GiB, each long sequence32GiB, whole campaign128GiB;
require148GiB initially free (20GiB reserve). Hash and flush before teardown.
All reached boxes keep stage inputs/outputs, not just successes. Failure retains
bounded window plus replay-critical inputs. No deletion to hide capture failure.

## Frozen evaluation procedure

Use ROS Humble, Gazebo Fortress full S20, observer/RGB-D, domain7, no GUI/RViz,
same source archive/build receipt/DEPLOYED.json/profile/library hashes. Exactly
one Gazebo stack; queue behind foreign owners. Before and after every run prove
clean ownership and zero residuals; stop only the owned process group.

Engineering supplies exact resolved DEPS and PROFILE paths in the frozen
dispatch appendix, hashes and offline expected-set artifact before dispatch_ready.
Commands use scripts/production/run.sh, not install/ or ad-hoc overlays:

```
scripts/production/build.sh --evidence "$A/build"
scripts/production/run.sh python3 scripts/production/check_install.py --output "$A/install.json"
scripts/production/run.sh python3 scripts/check_frame_contracts.py --mode baseline --output "$A/frame-baseline"
scripts/production/run.sh python3 scripts/check_frame_contracts.py --mode migration --output "$A/frame-migration"
scripts/production/run.sh python3 scripts/production/rehearsal.py --evidence "$A/startup" --semantic-deps "$DEPS" --build-receipt "$A/build/manifest.json" --profile-config "$PROFILE" --wall-time-s 600 --cleanup-time-s 90 --domain 7 --occupancy-backend observer --observation-sources rgbd
scripts/production/run.sh python3 scripts/production/simulation.py --evidence "$A/three-box" --semantic-deps "$DEPS" --build-receipt "$A/build/manifest.json" --profile-config "$PROFILE" --domain 7 --occupancy-backend observer --observation-sources rgbd --start --three-box --capture-physics --capture-suction-inputs
```

Rehearsal has zero scored units, no attempt-count limit inside600s; keep every
attempt. Repeated repaired-boundary failure returns to engineering, not retry
until green. Product three-box campaign is one unit with3 milestones: all3
complete, all safety/physical/admission checks pass, traceability/capture complete,
zero residuals. This is functional completeness, not a population reliability gate.

After three-box passes, run3 fresh-world capacity sequences, seeds0,1,2, cap30
each. Each is a shuffle of inch20,carryon,inch28,standard,large with6 of each.
Freeze the actual catalog/model dimensions, profile and generated order before
scoring. Respect existing catalog orientation/spawn settings. Future order and
nominal geometry stay solely with generator/evaluation, never online planning.

```
scripts/production/run.sh python3 scripts/production/freeze_capacity_workload.py --profile "$PROFILE" --seed N --count 30 --balanced-ids inch20 carryon inch28 standard large --output "$A/workload-N"
scripts/production/run.sh python3 scripts/production/simulation.py --evidence "$A/capacity-N" --semantic-deps "$DEPS" --build-receipt "$A/build/manifest.json" --profile-config "$A/workload-N/profile.yaml" --domain 7 --occupancy-backend observer --observation-sources rgbd --start --box-count 30 --capture-physics --capture-suction-inputs
```

N=0,1,2 in order, once each. Existing900s/box diagnostic budget gives27,000s
per sequence; not a production SLO. Stop and classify observation insufficiency,
search budget exhaustion, execution fault, no feasible placement within bounded
search, box cap, wall/storage budget, or unclassified (with raw reason).
Never equate these to physical ULD full. An execution/collection defect stops
later scoring until diagnosed. Fixes require a new freeze/generation and affected
regression plus three-box qualification; never splice sequence results across
revisions or retry a scored failure under the same case identity.

Claude may build using the frozen tool but cannot modify source, tests, configs,
tools, thresholds, dependencies or hand-edit installation. Record metrics and
suspects; engineering fixes under a new generation. No live Claude dispatch is
claimed unless a fresh registered session actually receives it.

## Outputs and completion

Evidence root docs/status/evidence/final_qualification/20261119; immutable run
subdirectories. REPORT.md, summary.json, case/cause/prevention ledger, per-box
records, timing intervals, candidate outcomes, layouts, exact commands and
artifact SHA-256 inventory. Report loaded count, first stack, floor utilization,
support/gaps, cycle times, stop reason per sequence; no baseline capacity gain
claim or physical maximum. Separate engineering, startup, frame, hardware-boundary,
three-box and long-sequence verdicts; missing proof is not_evaluated.

Put demonstrated prevention in existing build/install/behavior gates and
elfin-regression-closure skill. New code/docs/tests must agree; preserve historical
limitations. Close engineering via agent_complete; dispatch integration only
with concrete repair commit, exact plan revision and passed prerequisites.
