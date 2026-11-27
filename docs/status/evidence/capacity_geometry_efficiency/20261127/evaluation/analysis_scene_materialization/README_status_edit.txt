# Python phase-scene materialization: post-failure development

The running scored campaign remains on frozen `6ca6abfb`. The development
change below is isolated at `/tmp/elfin-phase-scene-copy-20261127`, commit
`a8cffcd5`. It has not changed that campaign's source, install or decisions.

## Observed cost and ownership

The closed seed0 fourth-box analysis joins380 scene constructions with their
subsequent decisions. The365 prefilter-rejected candidates cost872.773s of
`candidate_scenes` and118.283s of `candidate_prefilter`. All constructions cost
906.929s. The terminal analysis checks interval intersections separately; these
are Python preparation stages, not the native IK cache repaired in O4.

`build_operation_scenes` decodes one private input, removes only the associated
pickup object, resets its ACM, and deep-copies the entire scene three times.
Each phase adds its owned payload and serializes an immutable Snapshot. No
mutable decoded phase object is returned. Copying all static mesh vertices for
each phase is therefore unnecessary for output ownership.

The isolated change retains a tuple of unrelated obstacle references, resets
the local world/attached lists for each phase, and serializes immediately. It
does not mutate any retained obstacle object. Each invocation still decodes its
own baseline; there is no cross-call cache or shared mutable scene. Every output
still carries its own CDR and SHA. Collision shapes, margins, ACM rules, poses,
surface evidence and native consumers are unchanged.

## Verification and limits

`focused03`:41 existing/new scene and endpoint controls pass. The new retained
snapshot control covers meshes, octomap bytes, robot joint state, link padding,
scale, fixed transforms, colours, unrelated objects and later composition with
different payload geometry. `related02`:65 candidate/contract/scene-admission
controls pass; the runner records exact IDs and confirms the changed module is
loaded from the isolated development tree.

`phase01` joins request17192 to its archived admission geometry. It reconstructs
the nominal pick/release/settled transforms using the attachment's existing
inverse and the recorded container release/settled poses. The comparison uses
the request's unloaded local-check scene as its declared baseline; it does not
claim to recover the original pre-materialization scene bytes. Both builders
receive identical arguments. All three complete decoded PlanningScene messages
are equal; both pass the existing phase-payload validator, retain the input and
bind output hashes to actual serialized bytes.

One sample per implementation: old1.749608s / new0.240772s wall, old1.749118s /
new0.240660s CPU. This is a bounded local comparison on the same host as live
testing, not a latency distribution, whole-cycle speedup or capacity result.

The full terminal diagnosis also finds exhausted floor-reserved branch quota,
unused upper quota and unsuccessful outside-aperture IK attempts. Faster scene
construction alone does not prove more usable floor opportunities or a legal
carry path. Those mechanisms remain separate.

## Failed attempts and byte-equality boundary

The original `clone_probe_attempt02.py` tested deepcopy against CDR round-trip
copying and required byte-identical serializations. Synthetic controls passed,
but the archived comparison failed that assertion. Its original script/log are
retained. It asserted before saving byte arrays, so that first failed comparison's
intermediate bytes/timing are unavailable; this collection limitation is disclosed
in `OPERATIONS.json`.

The diagnostic03 follow-up retains all byte arrays before the unchanged
assertion, which fails again. Fields are equal, while even serializing the
unmodified original message twice produces different bytes. Exact offsets and
hashes are saved. Alignment-padding nondeterminism is a hypothesis, not a proven
byte-layout diagnosis. These failed checks remain failed. The later phase test
has an explicitly different purpose: full decoded-field/ownership equivalence,
with raw wire equality reported separately (false in all three phases). Frozen
artifact identities still require exact hashes; no stored identity is normalized
or exempted.

Harness failures are also preserved: attempt01 used a relative path despite
`run.sh` changing directory; focused01/02 hit unrelated launch-testing plugin
collection; related01 lacked the perception test-fixture path. No product test
body failed in those collection attempts. The corrected commands use absolute
paths, bounded collection and disabled plugin autoload for these pure offline
tests. No assertion, safety parameter or product budget was changed to pass.

## Remaining gate

Independent source review `713d70ba` found no blocking ownership, exception,
concurrency or ACM defect; see `../analysis_scene_materialization_review/REVIEW.md`.
Initial sequencing deferred integration until the campaign closed. An exact
bundle check then established that both changed primary files are outside the
protected set; the live process uses its independent clean workspace/install.
`36702f0b` integrates the reviewed change into the development mainline while
leaving the frozen source and install untouched. `integration_identity.json`
records both versions and their source hashes. This does not install the new
version into the active case. Build/freeze remain separate-generation work;
current scored results cannot certify this later implementation. No new live
case or scored retry was launched by these diagnostics.
