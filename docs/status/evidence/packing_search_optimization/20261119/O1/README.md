# O1 exact admission evidence

The production `BoundPlacementAdmission` now retains actual frozen attachment
geometry, its grasp transform digest and complete box-to-conservative rotation,
settled/release container poses, obstacle margins and the effective solver
parameters. A content-addressed compressed snapshot retains the observed hull,
exact confirmed-record bytes, volume cells, map source identity and upstream world
transform. Nominal candidates and actual grasp branches have separate JSONL
ledgers. Store writes are bounded at 256 MiB per request and failures propagate.

`verification_identity.log` and `junit_identity.xml`: 76 passed, zero failures,
errors or skips (57 new replay controls, 19 existing bound geometry controls).
The 48 finite pose/offset/tilt cases reproduce the production decision and reason
with 100% parity. This is a finite functional gate, not a population success rate.
CLI controls preserve healthy, missing-transform, wrong-map, double-rotation and
release/settled-mixup outputs under `verification_identity/`. Candidate/branch
cardinality, content corruption, nonhorizontal rejection and budget failures also
have behavioral controls. The initial reconstruction failure and its exact input
remain in `failure_geometry_roundtrip/`; the fix restores the tuple-valued frozen
envelope representation needed by its owner's repr-stable digest.

Replay one recorded branch with the production environment and the source overlay
listed in `manifest.json` (or after building the changed packages):

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/replay_placement_admission.py \
  --store <request-admission-directory> --sha256 <branches.jsonl replay_sha256> \
  --output <new-result.json>
```

`gen8_inventory.json` identifies all seven exact archived requests (3/1/3) and
397 logged admission branches, including request/trace hashes, measured sizes,
start joints, budgets and map identifiers. Full historical admission and complete
preparation replay are `not_evaluated`: rejected branches lack exact attachment
transforms and effective predicate inputs. The retained request/map/quality raw
CDR paths are inventoried for narrower reconstructible experiments. None of the
seven requests enters a numeric full-admission comparison using today's defaults.
Historical envelope plots must label their axes unknown; this change does not
reinterpret or overwrite any original plot. No simulation was started.

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/inventory_gen8_admission.py \
  --integration docs/status/evidence/final_qualification/20261119/root_g8_analysis/integration.json \
  --output <new-inventory.json>
```
