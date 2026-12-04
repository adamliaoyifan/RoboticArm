# Static platform and bounded pickup departure -- next design

Historical preliminary design. Frozen implementation task is now
`LOADING_STATIC_PLATFORM_DEPARTURE_20261114.md`, thread
`2026-11-14_1518_loading-s3-static-departure.md`; component evidence is
`S3_STATIC_DEPARTURE_REPORT.md`. The original observations below are retained.

Parent LOADING-TOLERANCE-GO-20261113; base ac45f3b7. Design only, not yet
dispatched: freeze exact endpoint wire/core policy and acceptance commands before
claiming implementation. Priority ahead of next scored O/G job.

## Measured basis

Job23 actual box2/platform contact during loaded carry; platform absent from
shared scene. Frozen17266state carry passes old scene, fails with configured
platform at4443. Frozen18720sample full plan additionally fails initial pick_lift
conservative-envelope/platform overlap29.874mm. Nominal measured model bottom
is above configured table by24.76micrometres; this is not physical accuracy.
No simulator perception tuning, margin relaxation or broad ACM removal.

## Required final behavior

1. Scene manager synchronizes configured pickup platform as well as ULD/pedestal.
   A shared small config-to-static-box specification module supplies world pose
   and dimensions to sync, admission and readiness. Platform centre comes from
   bottom pose composed with local half-height; arbitrary configured orientation
   is preserved. Disabled platform omitted. Reject malformed geometry locally.
   Missing/moved/resized/duplicate required static geometry prevents plan issue.
   Source config is accessible real deployment geometry, not simulator truth.
2. Platform remains present for full-arm local IK, alignment, loaded transport,
   every guide, whole certification, execution refresh and loaded scene. Existing
   bolted robot/pedestal ACM pair stays separate. No arm/platform exemption.
3. Pick support is a specific bound relationship, not a name-based exemption.
   Validate the known support object/plane/footprint, measured nominal box, frozen
   tool/box geometry and directed lift before granting any conservative-envelope
   contact treatment. Nominal payload may not penetrate support, nominal footprint
   must be supported and departure may not move into/squeeze against support.
   Any allowed envelope/support overlap must be derived from the exact frozen
   nominal/conservative geometry and current sampled state; no fixed3cm rule.
   Clearance must become full conservative clearance before ordinary carrying.
   Attachment itself remains rigid/fixed; uncertainty is not globally shrunk.
4. Scope support treatment only to pickup departure and only that payload/support
   pair. Native full-arm checks for other objects remain active. Existing
   ValidateRouteV2 support-pair fields can report such contacts, but higher-level
   geometry must validate them; an unconditional ACM permission is insufficient.
5. Native CheckGraspLocalPaths currently owns prior-local-box and has no measured
   nominal/support descriptor. Before implementing, freeze a narrow optional
   pickup-support input on this existing interface plus matching C++ policy.
   Empty descriptor preserves legacy isolated fixtures. Do not add v3 services.
   World grasp box/envelope/tool relation must not be confused with nominal box.
   Bound descriptor into endpoint candidate identity and source. Both native local
   proposal and independent final timed certifier enforce the departure contract.
6. Execution recertification must use the same departure condition before lift,
   then strict full collision policy for transport/exit. No automatic loaded
   reroute, no changing contact or attachment to fix a later collision.

## Required behavioral/native cases for frozen implementation plan

- Static sync and admission: translated/yawed fixture, correct normalization,
  platform disabled/enabled, missing/duplicate/wrong pose/size/frame/primitive,
  unrelated obstacles retained; typed service behavior, not text assertions.
- Supported departure positive with initial nominal clearance and conservative
  overlap derived from configured uncertainty; full robot/platform checks on.
- Nominal penetration, unsupported footprint, lateral squeeze/downward motion,
  wrong support id/pose/model, changed attachment, arbitrary support substitution
  and failure to reach conservative clearance must refuse.
- Late transport collision with same support object must refuse even if pickup
  support was accepted. Another obstacle/panel/arm collision must never be exempt.
- Original job23 unsafe carry still native COLLISION with platform; old scene
  fails new admission. At least one new complete native local+timed six-leg path
  must pass same configured platform and original O/ULD/payload. Missing required
  positives => not_evaluated; do not certify a system that only refuses all picks.
- Retain existing1277source/installed checks plus new behavioral suites and byte
  parity/build/install gates, zero failure/error/skip. Scope no fusion changes.
- Only after component qualification: NEW frozen default full-model O three-box
  job, one init,3COMPLETE/no retained payload, actual floor/floor/stack, source/
  Atlas/capture/teardown gates and zero forbidden loaded platform contacts.

Exact procedure/repetition/budgets/fixture numeric oracles must be frozen before
dispatch. Preserve job23 physical failure, original native matrices and model
quantities; no retroactive passing verdict. G input/init work stays next after
this complete O scene/departure integration.
