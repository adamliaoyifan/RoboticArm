# Agent contract (all CLIs)

This workspace is used by several CLI agents at once (Cursor, Claude Code,
Codex, others). Follow these files; do not invent a parallel log tree.

1. **Content index** — `docs/agents/INDEX.md` (read this first; follow only
   links needed for the assigned task)
2. **Role notes and workflow** — `docs/agents/README.md`
3. **Exact document format** — `docs/agents/FORMAT.md`
4. **Mailbox** — `docs/agents/discuss/OPEN.md` (query only rows matching the
   current agent/model; do not print or read the whole file)
5. **Sim exclusivity and teardown** — `.cursor/rules/sim-lifecycle.mdc` and
   `scripts/stop_sim.sh`. Only one Gazebo stack at a time; queue behind a
   running sim instead of launching a second world.
6. **Architecture** — `docs/architecture/README.md` (use its index to open only
   relevant normative documents; violations are defects)
7. **Debug evidence and dump granularity** —
   `.cursor/rules/debug-evidence.mdc` (applies to perception, planning, and
   end-to-end evals)
8. **Interpreter** — ROS's own `/usr/bin/python3` (3.10 on Humble) is the only
   interpreter for workspace tools and tests. `source scripts/setup/env.sh`
   before running them; a tool shell whose `python3` is miniconda's sees no
   ROS packages and no pytest, so keep conda environments deactivated.

Start every independent task in a fresh CLI/chat thread so unrelated long
context is not carried forward. Reuse a discuss file only for replies or a
higher-generation continuation of the same work-item lineage.

Keep command/tool output bounded to 2,000–5,000 tokens. Read targeted line
ranges, headings, matching mailbox rows, and evidence summaries; never dump a
complete branch history, evidence tree, large document, or `OPEN.md`. Prefer
one discovery pass, one coherent edit, and one proportionate verification pass.

## Maintainability principles

1. **Codex readability** — Optimize code and configuration for fast, reliable
   comprehension by Codex and human maintainers. Use descriptive names,
   explicit control flow, nearby contracts and invariants, and focused files;
   avoid hidden coupling, unexplained magic values, and clever abstractions
   whose behavior cannot be inferred locally. When behavior changes, update
   the closest documentation and focused tests in the same change.
2. **Functional modularity** — Organize behavior into cohesive,
   single-responsibility modules with narrow, stable interfaces and explicit
   dependency direction. Do not keep extending god nodes, managers, scripts,
   or shared utility buckets as the project grows. Split modules at ownership
   and failure boundaries, and make inputs, outputs, errors, state transitions,
   and boundary-level diagnostics observable so complex bugs can be isolated
   to one module before end-to-end debugging.
3. **Measurement before inference** — Reproduce and instrument a failure before
   changing behavior around a suspected cause. Record revision, environment,
   workload, sample count, stage boundaries, timings, and preserved failure
   artifacts; label direct observations, source-established mechanisms, and
   remaining hypotheses separately. Test competing explanations and do not
   spend scarce live or scored runs on an unmeasured ordering or timing
   assumption. If a failure path did not occur during verification, claim only
   the coverage actually demonstrated—never a success-rate improvement.

Cross-agent discussion is **file-based and asynchronous**: post or reply in
`docs/agents/discuss/<thread>.md`, list unanswered asks and runnable handoffs
in `OPEN.md`. The other CLI only acts the next time it runs. There is no live
RPC unless a separate scheduler controls a registered CLI session.

The scheduler entry point is `scripts/agent_scheduler.py`. It watches
`OPEN.md` and matches rows to registered sessions in `docs/agents/RUNTIME.md`.
Already-running CLIs are only directly schedulable when that registry row has
a fresh heartbeat, `state=idle`, and a supported dispatch capability such as
Codex `queue`; otherwise the task remains file-based until the agent next
reads `OPEN.md`. File-only sessions can poll matching rows with
`scripts/agent_poll_self.py` and keep a local queue. Register or refresh a
running CLI with `scripts/agent_register.sh`.

Roles are responsibility pools, not unique workers. `eng`, `reviews`, and
`test` may each be served by multiple concrete agents such as `codex`,
`claude-code`, or `cursor`; use `agent` / `to_agent` / `from_agent` fields to
identify the concrete worker when it matters. Also record `model` /
`to_model` / `from_model` when the model choice matters; for example, Cursor
running Opus5 may serve both `reviews` and `eng`.

When using satellite git worktrees for code isolation, keep cross-agent
coordination in the primary workspace's `docs/agents/` tree. Do not create a
second mailbox per worktree.

`reviews` clarifies and decomposes unified requirements, then dispatches
directly to the concrete owner/model. Consensus is optional and must not gate
dispatch unless the user explicitly requests it. Each resulting subtask has a
concrete agent/model owner, generation, base revision, exact plan revision,
acceptance criteria, required tests, commit evidence, and explicit
`dispatch_ready` state. That owner reads the indexed requirement, implements,
tests, fixes failures, commits, records evidence, and closes the subtask end to
end.

Plans must make acceptance decision-complete before dispatch: name every
metric and threshold, workload/input matrix, environment/profile, repetition
count and aggregation rule, exact command or procedure, required artifacts,
and the revision/dirty-state rule. "Works", "looks good", or a test name
without its expected observations is not an acceptance criterion.

An aggregation rule must also state the per-unit reliability it encodes. A
campaign that requires N consecutive passes is an AND over N units; say what
per-unit success rate is acceptable and check that the gate can distinguish it
from failure. A gate that returns the same verdict for a healthy system and a
broken one is not measuring the requirement. Every bar must be computable from
the evidence the run actually produces: if a threshold has never yielded a
sample across repeated runs, give it a minimum-sample rule and an explicit
`not_evaluated` outcome instead of letting it read as unscorable.

An eval task must not modify the artifact it is certifying under a
single-scored-run budget. Launch wiring, startup ordering, and readiness gates
are deterministic behaviour: fix them first in a non-scored rehearsal loop that
may repeat freely, then enter scoring. A failure occurring before the first
scored unit consumes no seed, moves no cursor, and changes no hash, so it must
not be charged against a scarce product budget; bound it by wall clock and
report its rate as evidence.

Offline gates for startup, readiness, and wiring repairs must be behavioural.
Asserting that a source file contains or omits particular text verifies the
spelling of a fix, not its behaviour, and will pass while the same live failure
repeats.

For experiments, evals, integration, and regression, a failed run MUST preserve
the intermediate data needed to diagnose or replay the failed case under
`docs/status/evidence/` using `.cursor/rules/debug-evidence.mdc`. The default
dump unit is a failed case at pipeline stage boundaries with a bounded trigger
window, not every internal value from every module. Do not tear down,
overwrite, or blindly rerun until the required artifacts are durable. If the
current instrumentation cannot capture them, the failure is incomplete
evidence: add capture instrumentation before spending another run on the same
gate.

Claim runnable work with `scripts/agent_start.sh`; close it with
`scripts/agent_complete.sh`. Routine subtasks do not hand testing to a separate
test role. The plan includes a final integration subtask when the unified task
needs whole-chain regression.

The discuss thread is authoritative for task lifecycle; `OPEN.md` is only the
current queue projection and `RUNTIME.md` is only transient scheduler presence.
Do not rewrite claimed requirements in place. Supersede them with a higher
generation in the same parent/subtask lineage.

Start a child agent only when the work has genuinely independent parallel
units. Pass the child only the task, exact pointers, revision, and acceptance
criteria needed for its unit; never use a full-history fork by default.

If you produce a decision, code change, plan, or eval, write a role note.
Skip ack-only turns. Test evidence stays under `docs/status/evidence/`.


## ULD interior frames and height consumers (frozen map, 2026-11-10)

**Revised 2026-12-10 (user ruling): the ceiling follows the container
CAD.** `ceiling_z=2.117` is the roof underside of `airport_container_real`
(all three STLs); the former `2.01`, in every scene file since the
2026-09-04 baseline, is the door aperture top. Interior HEIGHT is now
`ceiling - floor = 1.587`. `scene_tf_deploy_update.yaml` and the live
`scene_tf_site_20261210.yaml` carry 2.117; archives judged before this
date carry 1.48 / 2.01 and re-judge with their own recorded values. The
deploy-update reachability atlases and receipts were sampled against the
2.01 hull (`reachability_scene_hash` e57afbb5...): they are refused until
resampled.

Frozen scene values (deployment geometry, `scene_tf` config): inner
`floor_z=0.53`, `ceiling_z=2.117`, `1.49 x 1.97` — so the interior HEIGHT
is `ceiling - floor = 1.587`. `container_link` origin sits at the
container's OUTER datum, NOT the inner floor; in `elfin_base_link` the
container in the active `scene_tf_deploy_update.yaml` carries translation
approximately `[0, -1.059, -0.86]` and yaw `-90 deg` in `elfin_base_link`.
User reconfirmed the current deploy-update source geometry on 2026-11-11
and raised its ceiling to the CAD roof on 2026-12-10; the
older `[0, -1.5, -0.86]` entry does not describe this cell. The exact configured
translation is `[-0.0000116698, -1.0589999999, -0.86]` (rounded RPY constants
introduce the small X term). World/base transforms must come from the active
scene; world and base do not coincide in this cell. `0.53` is container-frame ONLY.

| Consumer | Frame | Height semantics | Range |
|---|---|---|---|
| solver `candidate_aabb` / constraint chain | container, FLOOR-relative | z=0 at inner floor | [0, 1.587] |
| planner `_inner_dimensions` / `_placed_aabbs` output | container, floor-relative | inner_size[2] = HEIGHT 1.587 | [0, 1.587] |
| planner `_placed_aabbs` INPUT (v1 wire) | elfin_base_link poses | converts via frozen scene | — |
| v1 `surface_map_2d` (topic / bridge / view) | container, floor-relative (height arrays) | z=0 at inner floor | [0, 1.587] |
| v2 surface contract `surface_z_container` | container, ABSOLUTE | floor .. ceiling | [0.53, 2.117] |
| G `query_cells_v2` grid.origin | container, ABSOLUTE | cell iz spans [origin.z+iz*r, ...) | [0.53, 2.117] |
| joint-operation O lease surface/volume | container, ABSOLUTE | voxel origin Z=floor; surface top=floor..ceiling; inner_size[2]=HEIGHT | [0.53, 2.117] / size 1.587 |
| certified release hull-boundary ranking | container, ABSOLUTE | pinned grid origin/centres and configured fixed hull bounds; release envelope centres absolute, dimensions are sizes | active scene floor .. ceiling |
| startup dual-sensor view lattice | container ABSOLUTE cell centres -> WORLD visibility | volume origin Z=floor; centre=origin+(iz+0.5)*resolution; dimensions are counts, not coordinates | active floor .. ceiling; source-bound scene transform |
| oracle `verify_candidate` hull | container, ABSOLUTE | reads `hull.ceiling_z_container` | [0.53, 2.117] |
| oracle `placed_clearance_leg` | container, floor-relative | scene-derived floor/height | [0, 1.587] |
| K01 oracle payload hull (`_k01_hull`, schema v4) | BOTH, named | `inner_size[2]`=HEIGHT 1.587 + `ceiling_z_container`=2.117 | both |
| planning aperture proposals/router | container ABSOLUTE input; opening-local internal | corner Z absolute; UV offsets from aperture centroid | configured aperture |
| standalone O planning / shared place_targets | container ABSOLUTE settled centre; WORLD tool/box outputs | measured support at settled pose; full enclosure at release + configured gap; dimensions remain sizes | active scene floor .. ceiling |
| P1 unknown-blocker ROI / P2 verified clear region / P3 structural projection | container, ABSOLUTE | coordinates use O grid origin at inner floor; sizes remain dimensions; structure is not cargo support | scene-derived floor .. ceiling |
| observed-only startup observation guard / camera intent | container ABSOLUTE bounds/corners; WORLD collision/optical pose outputs | floor/ceiling bounds become a HEIGHT only for collision-box dimensions; optical targets use active-scene opening corners | scene-derived floor .. ceiling |
| joint-operation bound placement frontier | container ABSOLUTE settled centre; observed native surface heights floor-relative | actual envelope at release erodes the observed hull; support uses measured settled pose; box dimensions remain sizes | active scene floor .. ceiling |
| joint-operation priority placement | container ABSOLUTE settled centre; observed raster heights floor-relative | nominal footprint/depth preferences only; support height is centre minus measured half-height minus active floor | active scene floor .. ceiling |
| canonical cargo authority / settled negative-space qualifier | container ABSOLUTE; native objects transformed to WORLD through active scene | nominal/collision poses and voxel origins are coordinates; all box fields remain dimensions; qualified free does not invent support | active floor .. ceiling; existing conservative bounds may cross the floor and remain blocked |
| joint-search offline capacity scorer | container ABSOLUTE frozen hull bounds | hull volume uses ceiling minus floor and the configured chamfer; scoring-side artifact dimensions are sizes, never online observations | active scene floor .. ceiling; volume in m³ |
| Newton packing case export and replay | container, ABSOLUTE | v2 surface heights and voxel origin use the archived absolute floor and ceiling. Native arrays are [z,y,x]. Only inner_size[2] is a height. World transforms come from the archived scene. | each captured hull, including historical cases |
| Newton N2 placement comparison | container, ABSOLUTE | Synthetic settled centres and voxel origin use the case floor. The production surface adapter supplies floor-relative support heights. Integer XYZ bounds index the ZYX volume. | synthetic T hull floor .. ceiling |
| occupancy hysteresis offline ablation | container ABSOLUTE sensor endpoints, origins and hull bounds | archived floor/ceiling remain absolute; length/width are sizes; native arrays are [z,y,x], indexed from the archived floor; diagnostic inputs grant no online authority | each recording’s frozen hull; cargo support below 2.00 m |
| C2 offline reconstruction and F fixtures | container ABSOLUTE centres, top surfaces, tool paths and hull bounds, scene transforms via WORLD | dimensions are sizes, recorded grids index from their own origin, synthetic HorizontalContactSupport raster heights floor-relative | F uses active floor .. ceiling, R5/R6 retain the C1 archive datum |
| Newton wrist sensor replay | sensor rays in the named optical frame, LiDAR origins and grid heights container ABSOLUTE, RGB-D surfaces and support in WORLD | joint-stamped FK and scene transforms set the optical poses. Dimensions remain lengths. | frozen scene floor .. ceiling for ULD observations |
| Newton fork sensor reference | container ABSOLUTE synthetic XYZ return, LiDAR origin and observer grid bounds | frozen C2 hull, XYZ indices from lower corner and floor, distances and cell sizes in metres | active scene floor .. ceiling |
| S1 offline height evidence | container, ABSOLUTE metres from the bound observer snapshot | sensor origins, measured layer intervals and conflict points are coordinates. The grid pitch and error bounds are lengths | captured floor .. ceiling, including S0 cuboid |

**NAMING RULE (user ruling 2026-11-10)**: a coordinate/bound field
carries a frame qualifier (`floor_z_container`, `ceiling_z_container` —
container-ABSOLUTE); a size field NEVER carries one (`inner_size`,
z = interior HEIGHT 1.587). A coordinate never rides inside a
size-named field. Historical offenders, all retired or documented:
payload `inner_size[2]` carried the absolute ceiling until schema v4
(oracle keeps a legacy read shim so v3 archives re-judge
byte-identically); scene config `inner.height` is HISTORICALLY the
absolute upper-Z (see `container_inner_dimensions` docstring — use
`container_inner_ceiling_z` / `container_usable_dimensions` instead);
the map descriptor's `ceiling_z`/`floor_z` are absolute and correctly
named. Any new consumer must state its frame here before reading a
height datum.


## Upper-layer research height consumer contract

| Consumer | Frame | Height semantics | Range |
|---|---|---|---|
| upper-layer research ideal snapshot / physical support | container, ABSOLUTE | box-centre and support-face poses; active-scene floor/ceiling, fixture-only | scene-derived; ULD surfaces within floor .. ceiling |
| G7 offline held support and controlled springs | container, ABSOLUTE | contact intervals and commanded bottom Z in metres, oriented dimensions are lengths | frozen fixture floor .. ceiling |
| G1 Gazebo initial world | container ABSOLUTE to WORLD via the active scene | C2 body centres and floor use the scene datum. Collision dimensions are lengths. Old poses stay in the environment and offline evidence. | active floor .. ceiling |
| Newton N3 synthetic release and support | container, ABSOLUTE | C2 frozen scene floor, ceiling and chamfer, tool positions and body centres. Collision half-extents remain lengths. | fixture floor .. ceiling |
| PE-v1 single-box ranker and W fixtures | container, ABSOLUTE | settled box-centre Z in metres, never a surface or size. Unknown and padded rows cannot propose placements | active scene floor .. ceiling |
| packing ranking, Newton episodes and simulated sensing | container, ABSOLUTE | settled centre, support and points from the active scene. Rank features use XYZ in metres. Box sizes are lengths. Convert floor-relative heights once and transform tools through scene TF | active floor .. ceiling |
| C++ joint decision shadow SceneGeometry / PlacementRegions | container, ABSOLUTE | support faces, nominal settled centres and hull bounds are coordinates; WDH/envelope dimensions remain sizes | pinned source floor .. ceiling; MVP archives use 0.53 .. 2.01 |

Native world poses convert through the active scene transform; world/base do
not coincide. Research fixtures use their declared scene, not a copied deploy
translation. Size fields carry dimensions only; coordinate/bound fields name
their frame. Tool contact-plane coordinates remain in their named tool frame.
