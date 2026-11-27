# Independent phase-scene ownership review

Reviewed commit `a8cffcd5bb1bb10ecb1308d5319b2220f8e427a6`: nine added lines
and one removed deepcopy in `build_operation_scenes`, plus the 53-line retained
snapshot/non-owned-field behavior control. **No blocking correctness issue found
in the changed ownership boundary.** This is a source/evidence review, not a
new product qualification or live result.

The old function bytes match the frozen 6ca6abfb tree; the reviewed new bytes
match the isolated development tree. Exact hashes and consumed evidence are in
`source_bindings.json`.

- **Ownership:** `deserialize_message` creates a private message per invocation.
  The obstacle tuple references only objects in that private decoded message.
  Both world-object and attached-object lists are reset for every phase;
  builder code neither modifies retained obstacle fields nor returns references
  to them. Serialization completes before each immutable Snapshot is retained.
  A later phase or call cannot mutate the bytes already returned.
- **Exceptions:** validation, pose construction or serialization can fail after
  local phase state changes, but only that invocation's decoded message and
  local result dictionary have changed. No partial OperationScenes is returned,
  no input Snapshot is mutated and no scene-owner write exists. The diff adds
  no exception catch or relaxed validation.
- **Concurrency:** concurrent invocations decode separate mutable messages;
  no new module cache or shared mutable container is introduced. Serialized
  byte outputs retain their existing ownership. This conclusion is established
  from object lifetime/control flow; no new multithreaded stress test was run.
- **ACM and payload policy:** the exact existing payload reset runs once on the
  unloaded local baseline, as before. Its unrelated pairs/defaults are preserved;
  later phase construction does not modify the ACM. Existing full-scene and
  pre-existing-attachment refusals remain. Geometry, contact allowances, limits,
  phase pose calculation and actual output-byte SHA binding are unchanged.

Existing `focused03.xml` has 41 testcases and `related02.xml` 65, with zero
failure/error records. The added control covers unchanged input bytes, retained
phase bytes after a second composition, consumer-copy mutations and non-owned
mesh, octomap, joint state, transforms, padding, scales and colors. Existing
payload validation and ACM controls cover the policy boundary; they were not
rerun by this reviewer.

The archived phase comparison shows all three complete decoded messages equal
and both builders passing `validate_phase_payloads`, on one declared baseline
reconstructed from a recorded local query. It does not claim the original
private baseline bytes. Earlier wire-equality assertions remain failed and
preserved: even repeated serialization of the unmodified input differs. This
supports using full field equality to review this local ownership change,
while preserving exact hashes for each actual artifact. Padding is a plausible
explanation, not a byte-layout diagnosis proved by these checks.

The one-sample timing result (old 1.750 s / new 0.241 s) supports investigating
the measured copying cost, but gives no latency distribution, total-cycle
speedup, additional floor opportunity or carry-success guarantee. Integration,
installed checks and any new scored evidence must use a separate generation;
the current frozen campaign certifies neither this commit nor a scheduler
change. No product edits, native/ROS calls or simulation were performed by this
review.
