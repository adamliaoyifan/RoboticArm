# RGB capture association -- 2026-11-18

User authorizes the nearest RGB within one 15Hz frame period, explicitly accepting
the observed 67ms gap. Represent that period rounded up to milliseconds as
`67000000` ns, inclusive. Base `7859b18a4a44daf4dcc6e1370cf3dc5ff63a67f0`.
Owner eng/codex/gpt-6; offline implementation only, no delegation or live scoring.

## Scope

Change passive selected-acquisition RGB evidence association only. Select the
nearest RGB already retained at freeze by absolute integer timestamp difference;
prefer the earlier frame on ties. Both stamps remain original; do not wait for
new messages. Record policy version, selected record, signed offset and bound.
Other required topics retain exact-stamp checks, and actual depth/input parity,
instance/generation, hash and optical-frame checks remain mandatory. RGB remains
associated context, never asserted to be the exact RGB consumed by segmentation.
Product perception, geometry, safety, scene and timing policies are unchanged.

## Acceptance

Deterministic finite controls aggregated AND, not a population reliability gate:
exact RGB wins; nearest earlier/later retained RGB within the inclusive 67ms
bound qualifies; equal-distance frames prefer earlier; 67000001ns does not
qualify. Missing RGB, duplicate conflicting chosen frames, incorrect image frame
or corrupt chosen bytes refuse. Adjacent depth/mask never replaces exact data.
Save actual association metadata, preserve exact-missing diagnostics separately,
and keep freeze immutable after a late callback. Exercise new healthy/negative
rules via the actual audit CLI and check exit code, verdict and named reason.

Official source-test procedure through `scripts/production/run.sh` and
`scripts/production/test_source.py`: test_acquisition_capture.py,
test_operation_capture_wiring.py and scripts/production/test_suction_input_evidence.py.
One final execution per parameterized case; zero failure/error/skip required.
Retain failed attempts before fixing. Production build via
`scripts/production/build.sh --evidence NEW/build01` must exit0 with unchanged
source inventory; `scripts/production/run.sh python3 scripts/production/check_install.py`
must report all checks passed. Newest policy audits immutable GEN4 raw inputs
through the real CLI into NEW/gen4_new_policy.json, expected COMPLETE with three
selected identities and box3 RGB stamp498630000000, signed offset-67000000ns.
Also audit with explicit exact policy: INCOMPLETE/exit1, not historical PASS.
If another invariant prevents COMPLETE, preserve it and report the actual
unresolved boundary; do not relax additional rules to meet that expectation.

## Evidence and limits

Use fresh `docs/status/evidence/rgb_capture_association/20261118/` for command,
revision/dirty state, source hashes, stdout/stderr, JUnit, case inputs, build and
install results. Budget256MiB, per synthetic case16MiB; source tests1200s,
build1800s, each audit120s. Preserve old GEN4 and prior plans unchanged. Label
re-audit as a user-authorized policy change, not a repaired historical verdict
or newly scored campaign. Missing-frame cause, live overhead and current-source
full-chain qualification remain not_evaluated. Update owning docs and role note.
