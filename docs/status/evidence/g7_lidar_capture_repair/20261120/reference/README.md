# G7 reference empty-tail consumer repair

Owner integration: G7-REPAIR eng/codex/gpt-6, generation1. Plan revision and
source base: `78440e8b18b8ac5276b08550086319b20e91d5f9`, with existing dirty
workspace retained by the parent. No simulator, scored case, build or commit
was started by this unit. These are offline mechanism controls.

## Observation and cause

Archived input:
`docs/status/evidence/g5_startup_observation_repair/20261120/claude_eval/coverage1/`.
`reference/last_contacts.txt.gz` decompresses to exactly zero original bytes,
whose SHA-256 is `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855`.
Both the length and digest exactly match `reference/summary.json`.
The independent driver has `capture_complete=false`, zero completed boxes and a
prepare refusal. Therefore it cannot prove pre-execution stage applicability.

The actual official consumer combined nonempty-content and SHA/size obligations
in one condition, mislabeling this valid identity `REFERENCE_RAW_IDENTITY`.
There is no observed zero-fallback, Unicode or producer hashing defect.
The consumer now reports `REFERENCE_RAW_EMPTY` independently of SHA/size.
Missing, invalid, wrong-digest and wrong-size bytes continue to refuse.
A physically empty gzip artifact is invalid even though Python's
`gzip.decompress(b'')` accepts it as empty content.

## Archived rejudgment

`archive.before.json` and `archive.after.json` are separate official CLI outputs;
their command records preserve argv, exit, stdout, stderr and duration. Both exit1
and return `INCOMPLETE`. The after result retains
`REFERENCE_PROCESS_EXIT`, `REFERENCE_CAPTURE_INCOMPLETE` and
`REFERENCE_CONTACT_STREAM_EMPTY`, replacing only the false identity label with
`REFERENCE_RAW_EMPTY:last_contacts.txt.gz`. `contact_evidence` remains missing,
not `not_evaluated`; 22 raw files were checked in both runs.
`archive.inputs.json` records the original compressed bytes, journals and result
identities; all archived input hashes stayed unchanged. The original audit
source is retained in `reference_capture_audit.before.py`.

## Official CLI controls and replay

`prepare_controls.py` constructs synthetic fixtures, explicitly distinct from
production observations. Two `gate-controls-v1` configs invoke the actual
`scripts/production/reference_capture_audit.py` CLI directly, with the gate
runner retaining input identities, dependency hashes, exact argv, verdicts,
named reasons, durations and stdout/stderr. All 12 controls pass: ten
pre-execution controls and two executed controls. The healthy pre-execution
control requires complete-driver/no-execute proof and reports contacts
`not_evaluated`; wrong SHA, wrong size, absent bytes, invalid gzip, execute
stage/goal/directory/release-report and incomplete driver refuse. Executed
nonempty contact evidence passes, while an executed empty tail refuses.

Commands (all exit0):

```bash
python3 docs/status/evidence/g7_lidar_capture_repair/20261120/reference/prepare_controls.py --workspace /home/adamliao/work/elfin_humble_ws --output docs/status/evidence/g7_lidar_capture_repair/20261120/reference/controls_inputs
python3 scripts/validation/gate_controls.py --config docs/status/evidence/g7_lidar_capture_repair/20261120/reference/controls_inputs/preexecution.config.json --output docs/status/evidence/g7_lidar_capture_repair/20261120/reference/controls_preexecution
python3 scripts/validation/gate_controls.py --config docs/status/evidence/g7_lidar_capture_repair/20261120/reference/controls_inputs/executed.config.json --output docs/status/evidence/g7_lidar_capture_repair/20261120/reference/controls_executed
```

For replay, choose a fresh fixture output, then use the two generated configs
and fresh gate output directories. Existing evidence is never overwritten.

## Scope and outstanding integration

Only the audit consumer, focused reference CLI tests and its nearest simulation
contract change. `physics_reference.py` is unchanged because its archived
empty-byte identity is correct. Parent owns build/install testing, role-note
integration, commits and task closure. Offline controls establish sensitivity
to the named invariants; they do not establish live contact capture reliability
or collision freedom. Installed-import verification remains the parent's gate.

Test setup attempts and any failed assertions are preserved in
`pytest.collection_failure*`, `pytest.failed_*`, XML and retained temp bundles.
The final source-dependency test command exits0: 55 passed, zero failed/error/
skipped in17.33s. Its command and result are recorded in `pytest.command.json`
and `pytest.log`/`pytest.xml`. `git diff --check` also passes for the three
changed implementation/contract files.
