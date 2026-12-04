# S2 acquisition-local unavailability and revocation

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-ACQUISITION-UNAVAILABILITY
- owner: eng/codex/gpt-6
- base_revision: 626d5c08faeefee25e8e5cb10e38c2538426d546
- plan_revision: 626d5c08faeefee25e8e5cb10e38c2538426d546
- depends_on: S2-LOCAL-BRANCH-SEARCH

## Measured trigger

O regression07 first prepare refused exact requested valid14.718s acquisition. Its history provenance records removal on INVALID_DOMAIN. Original invalid raw frame absent, explicitly incomplete causal evidence; actual subsequent26.269s valid/26.599s invalid same-box/generation frames reproduce unchanged production callback history1->0. See O_PROFILE_REGRESSION_07_REPORT.md and o_three_box_07/domain_callback_replay. This concerns handoff lifetime, not real geometric accuracy or fitting thresholds.

## Required semantics

Shared perception-owned history operation accepts explicit box/instance/generation/stamp/frame/model/reason metadata. A later unavailable frame with complete same-identity metadata removes only that exact acquisition if present; other immutable acquisitions retain their original resource/lifetime and identity checks. Same-acquisition contradiction removes its prior handoff. Instance/generation/model change still clears previous identity. Missing/malformed scope or a malformed claimed-valid domain preserves existing conservative revocation, with explicit reason. Explicit replace_context(None), reset and frozen-store revocation remain global; no automatic observation/motion.

Producer invalid-frame output carries actual contact-model version/hash even when fitted domain is unavailable. Its unavailable-frame path makes current-context unavailable and applies scoped history update; reset still uses explicit revoke. Planner consumer applies identical scope semantics. No latest substitution, timestamp renewal, stale geometry exemption, generic sensor-estimator change or loaded recovery. Same-box/stationary premise and freshness admission remain required.

Capture latest rejected raw domain message plus before/after history transition in bounded memory; archive it at handoff/current preparation boundary including failed lookup, with exact ROS bytes and provenance. No per-frame unbounded disk logging. Preserve original failed-frame gap.

Owned files: suction_acquisition_history.py, directed_suction_service.py, ros_suction_domain.py, detector thin wiring, planning prepare_node.py, focused history/detector/native tests and closest architecture/README; production install parity covers modified modules.

## Acceptance: deterministic conformance, not production rate

Run each constructed case once, AND across cases, every mechanism >=1trigger or not_evaluated. Freeze source+dirty bytes/plan before each run; zero concurrent edits. Required observations:

1. Same identity validA -> unavailableB with later stamp: named A retained byte/quality-identical, current context unavailable. Retain/frozen quality from A succeeds; request for unavailable B fails. No TTL renewal.
2. UnavailableA: exactA removed, other same-identity acquisition retained. Identity/generation/model change and malformed scope clear previous history. Explicit reset still clears all; same-acquisition geometry conflict still refuses.
3. Original map RPC/current joints/freshness/geometry checks still active. Expired A, modified detection and unavailable joints refuse independently.
4. Actual regression07 two-frame replay: preserve both unchanged raw hashes and baseline1->0. The old invalid message has no model hash, so incomplete-scope revocation must remain1->0. Separately feed the actual corrected producer path with loaded model metadata and same-identity newer unavailable frame: history1->1, exactA retrieval. Never claim modified inputs are unchanged replay; archive both scopes. This is callback/producer lifetime conformance only.
5. Invalid producer path reports correct box/instance/generation/stamp/frame/model and stops latest context, preserving A only on matching complete identity. Test actual thin method with captured/source fixtures, no spelling assertions.
6. Captured rejected input and transition at request boundary have exact raw/stored hashes, before/after records, reason and requested acquisition; bounded latest slot replacement, no perpetual frame dumps.
7. Native prepare fixture: publish unavailable newer message through actual ROS consumer and perception service (or actual producer method), then prepare previously selected A -> PLAN_READY with A stamp and whole native certification; exact rejected/stale/identity changed acquisitions still fail. Existing native preparation suite passes.

Exact focused source command through installed generated messages:

````
scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py -q src/luggage_perception/test/test_suction_acquisition_history.py src/luggage_perception/test/test_directed_suction_service.py src/luggage_perception/test/test_frozen_suction_service.py src/luggage_perception/test/test_acquisition_unavailability.py
````

Native command: existing frozen s2_view_execution_gate.py --native --suite preparation --plan this file, fresh numbered evidence dir/domain175;3backend exits0 and worker joined. Then production build and all install parity checks, including shared history/service/adapter bytes. Full S20 three-box is a later generation, cannot certify this change using regression07 verdict.

## Capture matrix

| Boundary | T1 | Trigger/T2 | Window/cap | Replay |
|---|---|---|---|---|
| source/plan |revision,dirty,hashes,commands,time|all attempts source+patch+plan|one gate32MiB|frozen command|
| history/current |identity,records,reason|valid/unavailable/reset inputs + output/clock|one deterministic case4MiB|focused tests|
| recorded replay |both CDR hashes + history|original recorded valid/invalid pair|2messages4MiB|actual callback|
| native prepare |request/source/stage/status|model,scenes,ROS replies,latest unavailable raw+transition|case256MiB|native suite|
| install/build |imports/source bytes|mismatch receipts|32MiB|production checks|

Total512MiB/gate, no sensor/simulator for these tests. Verify raw/stored hashes, all required case samples, no source drift, worker/native teardown0; missing artifact incomplete. Preserve every failure before edit/repeat. One scoped commit, owned paths only.

## Generation2 correction before testing

Source/interface review found original recorded invalid frame lacks contact-model identity. Therefore preserving it as complete scope would violate the conservative incomplete-identity contract. Generation1 acceptance4 is superseded before any test; implementation semantics unchanged. Generation2 explicitly distinguishes unchanged legacy raw revocation from corrected producer complete-metadata retention.
