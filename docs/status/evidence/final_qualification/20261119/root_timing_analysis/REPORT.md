# Independent timing review: original run and GEN6

This is an offline supporting analysis, not a replacement acceptance verdict. Frozen source/thresholds and original run files were not changed. Full raw-input identities and limitations are in the linked JSON files.

## Original third box: why the recorded execute call took452.690s

Run `current_three_box_acceptance/20261117/three_box_gpu`, revision cb3513fd. Its original runtime source archive is absent. Fourteen transitive custom-wire declarations were recovered from exact Git bytes, matched to the original build receipt and compared with current generated-wire declarations; all match. This permits direct CDR decoding, not historical kernel replay. See `../canonical_critical_wire_identity.json` and `../canonical_timing_rejudgment.json`.

Direct recorded observations:

- Third-box prepare call61.140s at driver boundary; response reports59.268s. Carry connection search19.701s, time parameterization0.223s, local paths0.404s, whole-chain certification2.161s. Nested scopes overlap and must not be added as independent stages.
- The issued and actually submitted carry both contain23 vertices and231.788s of planned motion. The `execute_leg:3`→`execute_leg:4` interval is241.192 ROS seconds, including its boundary work. This is a long planned route, not231s spent computing time parameterization.
- Raw planned J6 travel24.497rad and span10.093rad; J1 travel18.576rad. These are retained joint coordinates, not angles wrapped into a short equivalent route. No shortcut or safety qualification follows from this observation.
- All six prepared legs total259.648s of planned motion. The subsequent observation motion adds68.351s; all seven submitted goals together total327.999s. Comparing this simulation-time trajectory sum directly with452.690 host seconds is not an exact residual calculation.
- Before release-leg submission there are two `CURRENT_SOURCE_REFUSED` outcomes with `submitted=false`, followed by success at attempt2. They are current-map admission refusals, not two failed controller executions. Capture contains their original verdicts and native checks.
- Initial observed-release coverage is0%; a subsequent selected `interior_probe_01` observation reaches90.105%. Observing from another pose is measured work in the execution phase, not planning search.
- Other recorded ROS intervals include start validation8.090s, attached-suffix validation7.327s, vacuum-pending8.234s, release validation11.105s, and per-leg admission work. These are bounded stage intervals, not mutually exclusive native service CPU times.

Original records lack host timestamps at each execution event and a passive joint/RTF trace. Exact host controller/validation/observation attribution and historical transport/timeout causality therefore remain `not_evaluated`; the missing data cannot be reconstructed from current code. This successful run itself contains no controller timeout.

## GEN6: new actual motion instrumentation

Inputs: `../claude_g6/timing-three-box.json` and original metrics trace. `gen6_motion.json` retains both action UUID namespaces, raw named-joint travel, actual samples and script/input hashes.

| Box | Prepare response s | Carry search s | Parameterization compute s | Planned carry s | Dispatch-to-terminal host s | Observed joint RTF |
|---|---:|---:|---:|---:|---:|---:|
|1|33.776|5.545|0.163|78.299|78.360|0.99947|
|2|49.381|11.361|0.161|48.515|48.668|0.99837|
|3|118.700|72.532|0.217|116.169|124.323|0.93472|

For box3 the planned116.169s divided by measured0.93472 RTF is about124.28host seconds, close to observed124.323s. The available evidence supports planned motion length plus slower simulation progress for that carry interval; it does not establish the cause of the RTF reduction. Its entire execute call309.654s also includes other legs, barriers, attachment/release, map checks and post-place observation. Do not label the whole execute duration as carry/controller time.

The current kernel deliberately stops at retained checked polyline vertices. At the frozen0.3 velocity/acceleration scales, joint timing also respects existing hardware caps. Those mechanisms explain why a tortuous checked polyline can have a long issued duration. Changing winding, smoothing, speed or acceleration would change certified motion and is outside this qualification.

GEN6 whole-run host time986.743s; union of named outer stages961.210s;25.533s remains outside those stages. Driver scope942.587s, named stage union939.275s, unassigned3.312s. These are separate nested accounting scopes and must not be added together. The official timing report has no declared missing fields for the reached instrumented stages; uninstrumented internal optimizer phases are still not fabricated measurements.

## Actual connection-search deadlines

`gen6_native_carry_search.json` joins actual native RPCs by each plan's exact request identity and its recorded `:carry:` segment. Third box issued26 carry-connection requests:16 checked connections and10 `DEADLINE` results, consuming67.541s of summed service time inside the72.532s carry-planning scope.30 carry aperture-IK calls add1.061s within that same scope (27 checked,3 no-valid-IK). These are bounded search failures while preparing a subsequently successful plan, not10 timed-out physical executions. Box1 connections4/0deadline consume3.336s; box2 connections6/1deadline consume9.864s. Internal backend optimizer phases absent from the RPC diagnostics remain unmeasured.
