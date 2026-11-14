# Whole-operation offline evidence

This directory belongs to `PrepareJointOperationV2` / `ExecuteJointOperationV2`.
The older `scripts/placement_prior/functional_replay.py` continues to serve its
segmented route; it is not a whole-operation evaluator.

Run through the qualified production Python environment:

```bash
scripts/production/run.sh /usr/bin/python3 scripts/joint_operation/operation_corpus.py extract --run /path/to/observed/run --output /new/corpus
scripts/production/run.sh /usr/bin/python3 scripts/joint_operation/operation_corpus.py verify --corpus /new/corpus
```

Multiple `--run` arguments preserve input order. The extractor freezes captured
Prepare boundaries (including rejected candidates), measured domains/maps, native
scenes, request/response, model/config/Atlas, and linked execution evidence. It
checks raw/stored hashes, current custom wire definitions against the recorded
archive, model/scene identity and plan digests. No node, physics or controller is
started. Failed extraction leaves `failure.json` and its captured objects.

The sixteen strata use explicit floor/stack intent, the recorded aperture/hull
depth midpoint and directed quarter-turn box pose. Missing and unclassified
cases stay visible. Representative selection follows run/case order, never speed.
Seeds and original budgets are proposed paired workloads, not executed trials.

`executed_successfully` requires the matching terminal action and complete
controller-leg journal. It supplies a historical execution witness, not a cache
hit, physical qualification or authorization to reuse a certificate. Run-level
capture failures remain in `sources`; a useful completed case cannot turn its
incomplete three-box run into success. Native paired replay and independent
Atlas/cache benefit measurement require their own evaluator and frozen revision.
Source archives are provenance only; simulation reference/GT records are not
selected as planning inputs. `manifest.sha256` seals the generated index; `verify`
checks that seal and every stored/raw object and reference.

Compatibility is intentionally exact for this initial extractor: even an added
message constant produces a recorded wire mismatch. This is a corpus admission
rule, not a claim that the serialized fields are incompatible, and does not
alter runtime planning admission. Preserve the refusal; either capture the next
qualified run with matching definitions or separately validate an explicit
schema adapter. Do not silently decode an old schema as the current one.

A corpus with missing strata remains useful for inspection but is not a balanced
benchmark. `verify` checks artifact integrity; it does not execute MoveIt,
reconstruct every map page, or certify collision feasibility. Those checks belong
to the later native replay stage.
