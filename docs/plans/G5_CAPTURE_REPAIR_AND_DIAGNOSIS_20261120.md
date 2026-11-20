# G5 terminal capture repair and bounded diagnosis

## Scope

Repair the demonstrated single-box terminal exception capture omission. The g5 driver exits after NO_OBSERVED_MAP without the configured stationary failure hold; all five topics end about 0.4 simulation seconds after failure. Its approximately 8.3 simulation seconds of prehistory cannot satisfy a 10 second pre-window. Preserve both findings and original incomplete verdict. No geometry, observation motion, initialization, timeout, margin or judge threshold changes.

## Engineering acceptance

All terminal exceptions with an allocated failure collector must trigger and close it after the existing configured stationary hold, independently of error spelling or workload count. Recovered pre-pick refusals remain within the cycle and do not invoke a terminal hold. Collector absence still allows ordinary failure reporting. Tests exercise the real driver run boundary for observation, controller, native-admission and preparation failures, and successful/recovered cycles. No motion/release command is introduced by holding.

Run affected driver, initialization, capture and official failure-window CLI tests in the production ROS environment with external pytest plugins disabled. Require zero failures/errors/skips. Build with scripts/production/build.sh and verify source/install equality with check_install.py; preserve command logs and build receipt. A finite behavior matrix proves branch behavior, not reliability. No simulation is authorized for this engineering subtask.

## Claude diagnostic task (after engineering)

Read-only product, tests, tools, configuration and install. Offline diagnosis only; no Gazebo launch, scored case, observation motion or rerun. Original3 remains not_evaluated. Use the archived g5 coverage1 and g3 investigation; do not regenerate historical facts from current source. Bind source consumers to the archived launch manifest and current repaired commit separately.

Within 2 hours, execute once each of D1-D4; failed diagnostic scripts may be corrected only inside the new evidence directory, preserving every attempt. Maximum new retained data 2 GiB; reference existing bags by SHA-256 rather than copying. Do not modify historical artifacts.

D1: Decode every archived initial/view/failure GetValidity response and observer depth/self-mask status record using its manifest ROS type. Verify SHA-256 before decode. Report epoch, revision, integration stamp, state and reason; correlate with image/depth/info/joint stamps and the single executed pickup view. Trace sensor -> depth adapter -> self-mask -> observer integration -> validity consumer. For every edge give observed input/output count or explicitly unavailable. Identify the first failing boundary; distinguish no input, rejected input, out-of-hull input and no completed integration. Do not infer insufficient viewpoints solely from NO_OBSERVED_MAP. If an edge lacks evidence, return not_evaluated for that causal claim and list the exact topic/service/field needed.

D2: Read the existing rosbag SQLite and host/simulation clock metrics. Recompute per-topic first/last timestamps, failure bracket, pre/post coverage and max gap for all five failure-window topics; reproduce historical audit reasons with the frozen auditor (or mark its unavailable identity). Explain prehistory insufficiency separately from skipped post-hold. Quantify host/sim time ratio and whether the existing 25 wall-second hold could supply five simulation seconds; no guarantee from wall time alone. Inspect reference_audit.json/log and classify its missing records by applicability before suggesting changes. Preserve original INCOMPLETE.

D3: Independently verify the repaired run-boundary behavior with the exact command in engineering REPORT.md and inspect that no safety/motion/init policy changed. Expected: all declared finite controls pass, unsuccessful driver returns remain unsuccessful, recovered refusals do not hold, terminal exceptions do hold. This is offline coverage, not a live CARRY_FAULT test. Report source/install identity separately.

D4: Produce an implementation-ready missing-input table: deployment geometry authority (no simulation STL as online input), observation pipeline missing boundaries, capture prerequisites for any next live run. For existing authorized views, establish actual configured/issued poses; do not propose invented joints or new actions. No automatic live follow-up even if D1-D3 pass.

## Diagnostic completion and artifacts

Task completion requires REPORT.md, summary.json, commands.json, per-case decoded/stamp tables, missing_inputs.json and manifest.sha256 under docs/status/evidence/g5_capture_repair/20261120/claude_diag/. summary separates task completion, each D verdict, causal confidence and product not_evaluated. Minimum sample is one archived g5 failure for historical diagnosis and every declared behavioral control for D3. Zero available samples means not_evaluated, never pass. This is not a statistical success-rate gate. One unresolved causal edge may yield a completed diagnostic task with a missing-input contract, but cannot establish a root cause.

No new live acceptance until data supports a specific correction and capture readiness. Preserve all g4/g5 results and the disputed geometry-number corrections in the reviews note.

## Frozen dispatch binding

Repair product: `9d82b2280e71ebe6179d25e02c78bf55400b77cc`. Engineering REPORT.md at `docs/status/evidence/g5_capture_repair/20261120/` contains exact commands. `diagnostic_inputs.sha256` binds 7560 current production/dependency and archived g5 input files. Run its `sha256sum --check --quiet` command before and after; any drift blocks current-code verification and must not be repaired or silently re-frozen by the evaluator. Expected D3: 106 installed behavioral tests, 283 install checks, zero failures/errors/skips. Preserve the archived source versus repaired-source distinction. The parent task is PACKING-SEARCH-20261119, subtask G5-DIAGNOSIS generation 1, dependent on completed G5-CAPTURE; owner test/claude/glm-5.3. This is a new diagnostic subtask, not g6 product acceptance. No live launch is delegated.
