# Preserve explicitly consumed view acquisitions before association can refuse

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-READ-CAPTURE
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: 2d25e2026c7dea23bbf3738af889470bab3fd974
- depends_on: S2-ADOPTED-CAPTURE

Actual20 consumes two named post-view acquisitions then refuses ambiguous matching
before ordinary quality retention. Exact camera/domain CDRs permit both association
replays,but exact evaluator inputs were not pinned. Keep the incomplete run and
all original manifests. Actual19 functional success remains separately scoped.

Add optional diagnostic on-read callback to successful explicit-domain
GetPickupViewEvidenceV2 reads,after existing source recheck. Pass exact immutable
domain to detector's existing capture pin. Bound original reads deduplicate the
same acquisition. Successful post-view reads select exact input even when later
association refuses. Failed or changed-source reads never select. Retain selection
remains;rename detector callback to describe both paths. No slot,ring,byte,TTL,
wire,perception,association,quality,geometry,packing or motion behavior changes.
Optional callback errors must not change successful typed view bytes or validity;
record warning/capture status. Missing exact staged input remains incomplete.

## Scope and acceptance

PickupViewService constructor/get,detector callback/registration and focused
tests,closest architecture/production README. No Gazebo/live run in this unit.
One finite behavioral AND matrix,>=1 sample per listed branch,0 failures/errors/
skips. This is deterministic conformance,not a reliability or latency estimate.

1. Prechange baseline reproduces a successful named view read with0 selected
   evaluator cases when no frozen retention occurs;archive original sources.
2. Successful exact named read before any retention persists original evaluator
   depth/labels,instance/generation/integer stamp and view wire bytes. Actual
   constructed ambiguous association after read refuses while input survives.
3. Initial retention plus16 repeated bound reads plus2 unretained post-view reads
   uses3 slots;failed later association cannot erase them;fourth fits/fifth gives
   unchanged capture_limit. No incidental Detect selection regression.
4. Expired/missing/malformed binding,wrong domain/detection/generation and source
   revocation during copy produce0 callback selections/no partial success.
5. Missing ring input,ring eviction,callback I/O exception/disabled diagnostic
   preserve ordinary result;exact input missing explicit,never nearest frame.
6. Source/installed regression retains frozen quality/camera,ROS173/174,fixture,
   raw selection and whole recovery behavior. Real detector callback exercised;
   actual constructor forwards callback without a source-text assertion.

Procedure:production/run.sh /usr/bin/python3 view_read_capture/gate.py source
source01 (test_source.py plus explicit matrix in gate);build51 fresh stable
receipt/check_install;gate.py installed installed01 with --noconftest,installed
module and detector origins/source byte parity. No application source override
in installed mode. Preserve case CDR/arrays/JUnit/log/source snapshot and exact
commands before retest;required capture missing=not_evaluated. Source/build
hashes stable,foreign dirty files recorded but not staged. Owned commit/done note.
Keep finite unit<=256MiB retained;8MiB case unchanged,compressed arrays/CDRs.

|Boundary|T1|T2 payload/window|Cap/replay|
|---|---|---|---|
|named read/adoption|binding/domain/stamp/status|one staged evaluator frame,typed request/response,callback selection|8MiB/case;new tests|
|association refusal|before/after domains,reason|constructed actual view CDRs/association result and surviving exact evaluator input|same case;new tests|
|source/install|command/hash/origin/time|source snapshots,Junit/log,case artifacts|256MiB unit;gate.py/check_install|

This repair does not authorize merging overlapping detection hypotheses or
change conditional unique matching. Diagnose duplicate-vs-distinct candidates
offline before any new live attempt;no blind simulation rerun. Full parent goal
retains G/O,mixed sensors,compact deepest stacking/outward,independent Atlas/route
evaluation,broader acquisition matrix and real ULD qualification.
