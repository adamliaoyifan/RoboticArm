# 2026-11-10 -- Upper-layer action selection and perception discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User explicitly requests discussion only, not development. This note records
design proposals and open choices; it is not an approved implementation plan
or runnable dispatch. No source code, experiment, simulator or production
routing changes were made in this turn.

## Proposed decision sequence

Use measured cargo/support geometry and measured incoming box geometry to
generate geometric placement candidates, then evaluate action-specific
feasibility with compatible grasp candidates. Prefer ordinary placement when
both actions satisfy the initial acceptance rules; consider upper-layer
placement when a suitable measured slot exists and that action is verified
feasible. A filling percentage, layer index, generic BIN_FULL, or one planner
timeout does not establish that condition. Retain geometric rejection,
bounded-search exhaustion and unknown-perception outcomes separately.

The existing production contract already calls COMPUTE_PLACEMENT before
PLAN_PICK and EXEC_PICK. New action selection and grasp compatibility should
be decided before executing the existing pick capability. Evaluate tuples
of final slot, grasp contact/offset and place action. Reuse the existing
offset-pick implementation, with the destination determining which offset
is suitable after inversion. Once carrying, actual tool-to-box transform
must constrain the remaining choices; a required different contact offset
needs explicit regrasp/return recovery, not an in-air parameter change.

Do not discard otherwise valid geometric slots solely because downward
placement fails before the upper-action evaluator can inspect them. This
requires an explicit boundary between geometric fit and action-specific
feasibility; it does not authorize bypassing universal hull/occupancy rules.

## Perception and action candidate

An upper-layer candidate is not only an XYZ point. Needed observations and
derived geometry include support region/boundary/normal and height uncertainty,
support front edge, gaps/steps, free space to the known ULD hull/ceiling,
approach corridor and tool withdrawal space, incoming box dimensions/pose,
and timestamp/map revision/geometry identity. A final pose, a temporary
handoff pose, an insertion direction and a compatible grasp must agree.

Reuse surface_2d for candidate discovery where appropriate, then examine
local 3D measurements/free/occupied/unknown data near the selected route.
Height-only maps do not establish arbitrary overhang/cavity geometry or
millimetric clearances. Known container geometry is an allowed prior; unknown
cargo space must not be treated as free. Occluded support/corridors require
an additional settled sensor view or an explicit unverified outcome.

Camera/lidar geometric observations cannot establish arbitrary internal COM,
support load capacity, friction or crush strength. Initial operating envelope
must state allowed box/support class and COM/load assumptions. Stable support
at release is a distinct constraint from a visually flat surface.

Current inspected interfaces: ComputePlacement returns SlotSpec/final poses;
SurfaceContractV2 contains surface height, valid/state/confidence and identity,
while ComputePlacementV2 carries map revision. They provide useful foundations
but do not by themselves describe the full handoff/contact-mode sequence.

## Proposed simulation progression

G1 previously tested synthetic fixed-tool geometry and selected pose IK,
not an online sensor-to-action loop. A small controlled simulation fixture
with ceiling, a real collision support stack, and incoming box is the useful
next experiment after agreeing the scope. Keep observations measurable and
the fixture reproducible before random mixed cargo.

Two distinct tests are needed: (A) test-only geometry/contact-action validation
with explicit known fixture inputs, and (B) the same world driven by actual
simulated camera/lidar perception and production-style decision inputs.
Ground truth belongs only in fixture generation and scoring; it must not
be injected into production perception/placement callers. A pass in A is not
a claim about perception, and a detection pass is not an action pass.

Discriminating scenes should include normal placement feasible, normal action
blocked by ceiling but upper action feasible, no action fitting, and insufficient
observation. Add adverse COM, friction, support shifts and perception errors
after the basic deterministic path is measured. Observe selection reasons,
pose/support errors, path clearances, handoff stability, support displacement,
push progress, final measured pose and recovery. Quantitative thresholds,
repetitions and evidence requirements remain to be agreed before dispatch.

## Open choices

- User confirmed first-version coverage must include irregular top surfaces
  formed by real luggage; a flat-carton-only product scope is insufficient.
- Physical envelope: box dimensions/masses, COM uncertainty, allowed inversion,
  support stiffness/mobility, friction range and minimum insertion clearance.
- Release criteria and observable recovery when visual feedback or progress
  is lost; compare native joint-feedback-allowed and strict visual-only cases.
- Initial action preference: ordinary-first fallback, or cost-based selection
  when both feasible (ordinary-first proposed for initial validation).
- Whether a picked box can be returned for regrasp, and where it may be held
  while requesting another map observation.
- Separate acceptance for selection, perception, complete motion, contact
  success and final verification; no acceptance thresholds fixed by this note.

## Pointers

- `docs/architecture/production_orchestration.md`
- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md`
- `src/luggage_msgs/srv/ComputePlacement.srv`
- `src/luggage_msgs/msg/SlotSpec.msg`
- `src/luggage_msgs/msg/SurfaceContractV2.msg`
- `src/luggage_msgs/srv/ComputePlacementV2.srv`
- `docs/agents/eng/2026-11-10_1554_uld-upper-layer-offline-g1.md`

## Confirmed irregular-support scope

The user requires irregular real-luggage support in version one. A flat fixture
is still useful as a diagnostic baseline, but cannot satisfy product acceptance.
G1's fixed support prism does not validate this requirement.

Candidate construction must reason over actual local contact patches, gaps,
steps, slopes, protrusions and potential support motion. A fitted average
plane or a footprint support percentage cannot alone establish stable load
transfer. The projected contact hull/COM test is only a necessary simplified
check when contact normals, friction and support stability are uncertain.
The complete slide corridor may have a higher bump than the final landing
area, so final-pose fit is insufficient under a ceiling.

Use a reproducible small fixture of several actual luggage collision shapes
at different heights/orientations, with retained ceiling, gap, handles/wheels
where present in validated source models, plus controlled mass/friction/COM
variations. Validate the same fixture through simulated camera/lidar rather
than supplying its known layout to online decision modules. Distinguish
acceptance of some admissible irregular surfaces from a promise to handle
every arrangement. Active rearrangement of lower luggage, allowable target
tilt during pushing and support displacement limits remain open decisions.

## Verification

Documentation-only discussion. No tests or simulations run. Repository
diff/agent-contract checks are required before reporting this note complete;
existing shared diagnostics are retained under
`docs/status/evidence/uld_upper_layer_feasibility/g1_development/`.
