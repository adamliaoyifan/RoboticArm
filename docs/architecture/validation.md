# Regression closure and trustworthy acceptance tools

This contract applies when repairing recurring failures or changing a test
runner, judge, replay, evidence collector or acceptance aggregator. Product
geometry, safety and timing policies remain defined by their existing owners.
The motivating cases and evidence are in
[the monthly review](../status/reviews/MONTHLY_REWORK_REVIEW_20261117.md).

## Keep checks tied to current consumers

A blocking check must protect a named invariant for a current consumer in the
declared acceptance scope. State that relationship in the owning contract or
plan; do not create a second registry. Public entry points and installation
paths can be contracts. Private method names and historical file layouts are
not substitutes for behavior at a supported boundary.

When retiring an interface or tool, update its active tests, inventory pointers
and documentation in the same change. Remove a compatibility path or workaround
only after checking its consumers and the condition that required it. Preserve
historical evidence as history; it cannot require retired source to remain live.
Replace obsolete assertions with coverage of the surviving invariant where one
exists, rather than retaining dead code to satisfy the assertion.

Keep selected-path product checks, environment readiness and out-of-scope
migration/hardware debt distinct in the result. Unrelated debt stays visible
without vetoing a scoped result or being counted as a pass. A selected-path
safety failure or unresolved dependency still blocks that scope; a scoped pass
does not establish whole-project qualification.

## Separate rehearsal from product scoring

Use the existing [startup rehearsal policy](../../.cursor/rules/sim-lifecycle.mdc#rehearse-startup-before-spending-a-scored-slot)
when defining a campaign budget. Bound pre-scoring startup by wall time, keeping
every failed attempt and its duration visible; do not inherit the product's
single-run limit as a one-attempt environment budget. Its unchanged-artifact,
capture, teardown and zero-scored-case conditions still apply. Once scoring
starts, the frozen product retry policy applies. Supersede an already claimed
plan prospectively; never reinterpret an archived failure as a pass.

## Repair the failed boundary

State the violated invariant and the first differing boundary, then test the
actual consumer chain. A helper-level test cannot substitute for a converter,
service, installed import or official CLI that previously bypassed that helper.
After a second repair of the same invariant, inspect its complete producer,
transport, consumer and verdict path before another local patch. This is a
review boundary, not a requirement for an additional worker or approval.

Optimized/reference equivalence must include the contract's state, refusal,
deadline and ownership cases, not just successful numeric outputs. Use a
controlled clock for deadline semantics and real intervals for timing claims.
Resource ownership tests include an external reader outliving its repository.

For byte-bounded recorder history, qualify aggregate serialized traffic against
the required time window using the same clock domain. A simulation-time byte
rate cannot establish wall-time transport throughput. Test native retention
and the actual per-topic recorded-byte consumer; live subscription history does
not prove recorder history. Account separately for producer/consumer buffers,
snapshot multiplicity, SQLite overhead and downstream evidence-reader caps.
Increasing cache capacity changes both RAM and possible retained disk bounds;
a disk allowance is not a memory allowance. Capacity qualification does not
establish live delivery or eliminate the final per-topic window gate.

## Qualify the judge through its real entry

Before freezing a changed acceptance tool, run a healthy control and a negative
control for each repaired invariant through the same official command. Require
the planned verdict, exit code and named rule; a crash or an unrelated refusal
is not coverage. Include missing/empty/short evidence, wrong identity and
contradictory result cases when those are relevant to the tool. Inputs used as
observed facts must come from the adapter; healthy test factories cannot fill
missing production measurements. An independent expected unit/region/test set
must determine completeness, rather than the result's own count or digest.

`scripts/validation/gate_controls.py` automates this control-run discipline:

```bash
python3 scripts/validation/gate_controls.py --config controls.json --output NEW_DIRECTORY
python3 -m unittest discover -s scripts/validation -p 'test_*.py' -v
```

Config schema is `gate-controls-v1`. `command` is argv (no shell), with
`{input}` and optionally `{output}` placeholders. Relative `cwd`, input and
`tracked_files` paths resolve from the config directory. Declare all relevant
judge dependencies in `tracked_files`; the config, inputs, control runner and
resolved command executable are additionally hashed. Each case has a unique `id`, `kind`
(`healthy` or `negative`), input file and `expect` with `exit_code` and `verdict`.
Healthy controls must expect `PASS` or `pass` and exit zero; negatives must exit nonzero, differ from the
healthy verdict and declare `reason_contains`. `verdict_pointer` and
`reason_pointer` select JSON fields; reason matching is against a string or
individual string entries of an array. Choose a specific stable rule, not a
generic word. `timeout_s` defaults to 30 seconds per control. Results are read
from `{output}` when declared, otherwise from JSON stdout. The existing A0 CLI
is exercised with a synthetic content-addressed fixture in
`scripts/validation/test_gate_controls.py` as a working integration example.

The runner preserves config, exact case bytes, stdout/stderr, argv, file hashes,
wall duration and each failure under a new output directory. It refuses to
overwrite and stops on declared input/code drift. Its exit codes are 0 for all
declared controls meeting expectations, 1 for a control failure, 2 for a config
or invocation error. Passing negative controls proves tool sensitivity only:
it is not a product acceptance verdict, input-provenance proof or reliability
estimate. It cannot detect undeclared dependencies or transient edits restored
between hash checks. A wrapper around an internal function must be labelled as
such; it cannot stand in for the official entry.

## Preserve identity and limit retesting

The frozen capture configuration determines which RGB evidence is required.
See [pickup capture](pickup_recording.md#simulation-capture) for the identity
and integrity checks.

| Capture path | RGB required for the selected observation |
|---|---|
| In-process event pickup with `--capture-suction-inputs` | The local Pick must contain the exact RGB. If a passive copy exists at that stamp, it must agree. A missing passive RGB stays visible in the receipt. |
| Passive capture with `rgb-nearest-15hz-v1` | Accept the nearest RGB already retained at freeze within 67 ms inclusive. Prefer the earlier frame on ties. This supplies context only. |
| Passive capture with `--rgb-policy exact` | Require the RGB at the selected stamp. |

The 2026-11-18 passive rule allows one 15 Hz period rounded up to milliseconds.
Preserve bytes, acquisition stamp, optical frame and signed offset. Reject
missing or ambiguous required records. An associated frame cannot replace
a required local Pick. The depth, masks, cloud and selected instance and
generation must still match. These audit policies do not change production
pairing, perception joins or motion admission.

Use the existing [production build/install checks](../../scripts/production/README.md)
and [failure evidence rules](../../.cursor/rules/debug-evidence.mdc). Keep run,
collector, judged artifact and judge identities distinct. A historical path or
today's hash cannot prove the original bytes. Preserve original results when
rejudging and write a new result with its input hashes and judge revision.

Retest the dependency closure affected by a repair. Keep unaffected evidence
only with an explicit identity/dependency argument. Separate a user-approved
workload/threshold change from a defect and issue a new generation where needed;
neither silent relaxation nor unconditional rerunning of every matrix is valid.
No additional product thresholds are introduced by this contract.

For relocatable model assets, distinguish raw artifact identity from a versioned
identity used to qualify reuse. Keep execution certification bound to its exact
captured model bytes. A reusable identity may resolve explicitly declared
resource fields to package-relative names and content digests; it must retain
all other model fields and reject unresolved dependencies. Never strip arbitrary
paths, compare hash domains interchangeably, or regenerate a qualification at
runtime to make a mismatch disappear. Exercise relocation with identical
dependency contents as a positive control and changed dependency contents as a
negative control through the actual loader. If an experiment requires an
optional facility such as an atlas, verify actual installed-consumer activation
before scoring; configured paths and a launch-time identity match alone do not
prove activation. Existing fallback modes remain explicit experiment inputs.
