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

Joint-search archived input indexing uses
`luggage_planning.eval.archived_search_inputs`. It retains hash-bound original
RPC references instead of copying every repeated full mesh scene. It enumerates
both successful and terminal failed preparations. Reconstruction requires the
original measured attachment, admitted pose, frozen map and full native scene;
missing or mismatched inputs refuse. Reconstructed conservative poses disclose
floating-point transform roundoff (bounded to1e-12m), never grid snapping.
This native candidate replay begins at historically submitted bound candidates:
it does not measure unrecorded EP/EMS generation, perception or complete live
preparation. The full fixed-sequence live gate remains separate.

`joint_search_replay.py --index <index> --output <fresh> --cases <IDs...>
--candidate-limit 2 --rounds 5 --wall-time-s 5400` executes the declared original
candidate prefix through installed A/B/C planners and read-only native services.
Rounds alternate ABC/CBA. Each mode uses the original case budget, identical
model/configuration and no historical path cache. Every native boundary and
trial remains retained; stop_after_trial stops only between attempts. The wall
clock is measured directly; port scopes and residual overhead are reported
separately. Unselected cases and full preparation remain not_evaluated.

`archived_witness_replay.py` takes the same index/output arguments and rechecks
all retained original route requests, comparing collision/sampling verdicts and
fixed successful contact/release FK. Original request identities remain attached
to separate replay call indices; timings are not equality assertions.
`archived_shared_mechanism.py --case original3:0` selects the first original
pair with exact equal PICK checker inputs and different settled placements. It
runs B/C once each outside the timed comparison, retaining native phase counts,
shared result kinds and full certificates. No matching pair is not_evaluated;
that control alone cannot establish a speed or capacity benefit.

If the replay owner exhausts its wall allowance between rows,
`joint_search_replay_continue.py` can run only never-started rows in a fresh
output directory. It verifies the prior summary, input index, installed Python,
script and native binary hashes and prior teardown. Completed SEARCH_INCOMPLETE
rows remain consumed; no failure is retried. The separate continuation records
the native-process restart and links the original summary instead of rewriting
it. This is continuation of the declared finite matrix, not a new scored chance.

Joint work grants record `(item, group, native_allowance_s, granted_at,
request_deadline)`. A native allowance limits solver computation, while scene
serialization, evidence capture, cache accounting and response delivery consume
the shared request wall budget. They do not create an additional short transport
deadline. Admission still requires enough remaining time for the full frozen
allowance; native certification receives that explicit cap. Legacy certification
retains its existing default. Any valid response beyond the request deadline is
still diagnostic only. A changed scheduler build requires a new performance
measurement; earlier timed results retain their original artifact identity.
