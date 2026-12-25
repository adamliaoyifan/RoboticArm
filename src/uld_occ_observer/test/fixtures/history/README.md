# Observer regression inputs

Run the Python tests from the workspace root with the built ROS overlay, an
empty localhost-only ROS domain and an isolated ROS home. Set
`OBSERVER_CORE_CLI`, `OBSERVER_PROFILE_CLI`, `OBSERVER_EVAL_NATIVE` and
`OCC_FS_NODE` to the installed executables for the same build. The S2 tests
also accept explicit `OCC_S2_PROFILE_CLI`, `OCC_S2_EVAL_NATIVE` and
`OCC_S2_NODE` overrides or an isolated `OCC_S2_INSTALL` prefix. Run one
observer at a time. No simulator or formal campaign is needed.

## Required inputs

The checked-in `../TEST_MANIFEST.json` describes 18 scenes. The S2 tests
load the same 96 ordered 2 cm and 5 cm groups as
`occ_octomap_repair_2cm_20261031/s0_g3/O6_GROUPS.json` at
`4cc811129b82ee5c5e72aa90380bd54cc44d583f`. The group comparison omits only
`geometry_file` and `config_file`. It includes their hashes, the quotas
and the full frame schedules. The direct 2 cm controls use the identical
`config_r0p02.yaml` bytes. The original run01 manifest remains unavailable.

`observer_fixtures.py` checks each small input here by SHA-256. All paths
in the table are relative to `docs/status/evidence/` unless marked as source.
The command file is inert text. Only the current generator and exporter run,
with the historical scene at its original relative path in a temporary tree.

| File | Local commit | Original path |
|---|---|---|
| scene_tf.yaml | f398f4abaf27ac9587a3bcf58940bb42f52df510 | source `src/luggage_description/config/scene_tf.yaml` |
| fabricated_failure.json, dropped_identity_free_trace.jsonl | 4cc811129 | `occ_octomap_repair_2cm_20261031/s2_review/` |
| footer_only.jsonl | 4cc811129 | `occ_octomap_repair_2cm_20261031/s2_g3_review/` |
| hold-no_input-0.json | 4cc811129 | `occ_octomap_repair_2cm_20261031/s2_gen7_review/injected_hold/` |
| RESULTS.json | 4cc811129 | `occ_freespace_final_20261102/implementation_g3_review/` |
| recomputed_verdict.json | 4cc811129 | `occ_freespace_final_20261102/implementation_g4_review/` |
| COMMANDS.sh.txt, COVERAGE_S3.md | ef83cd14d535d2b29858070a235b4dd480a4359d | `occ_freespace_final_20261102/scoring_s3/` with COMMANDS.sh renamed |

The current S3 report test requires the original G3 F matrix. It reads a
local Git archive into pytest's temporary directory. For an exported source
tree, supply the unpacked matrix directory with `OCC_OBSERVER_G3_MATRIX`.
A missing or changed matrix fails the test. To prepare the directory from
a repository with the retained commit, run these commands in Bash.

```bash
set -eo pipefail
source scripts/setup/env.sh
export OCC_OBSERVER_G3_MATRIX="$(mktemp -d)"
git archive 4cc811129b82ee5c5e72aa90380bd54cc44d583f:docs/status/evidence/occ_freespace_final_20261102/implementation_g3/f_matrix |
  tar -xf - -C "$OCC_OBSERVER_G3_MATRIX"
```

The test hashes a sorted SHA-256 listing of all 722 relative file paths
and contents. The report judge checks the summary and counts 360 case
directories. This tests report binding and tamper rejection. It does not
rescore the 360 cases against today's binaries.

## Original archives

Five historical checks retain their original pytest IDs. Only a wholly
absent, unrequested archive can skip. A present bundle with a missing
dependency fails. Use `OCC_OBSERVER_HISTORY_STRICT=1` to require every
archive at the default `docs/status/evidence` location. Setting
`OCC_OBSERVER_HISTORY_ROOT` to an alternate evidence directory also
requires every selected archive. For example, after setting up the overlay
and binary paths, run the historical checks alone with strict handling.

```bash
OCC_OBSERVER_HISTORY_STRICT=1 /usr/bin/python3 -m pytest -q src/uld_occ_observer/test \
  -k 'test_partition_rejects_duplicates_missing_and_extra or test_row_table_bound_to_coverage_document or test_red_baseline_artifact_recorded or test_formal_verdict_binds_run_and_preserves_qualification or test_gen7_saved_artifact_lacks_the_new_evidence_and_cannot_pass'
```

The G4 paths below are under `occ_freespace_final_20261102/implementation_g4/`.
Each row also has a required functional test. These tests cannot certify
the absent original runs.

| Historical input and check | Independent functional test |
|---|---|
| `occ_o6_o7_20261029/run03/selected_groups.json` must partition 144 IDs into the recorded 28 and 116 with the real failure retained. | `test_partition_on_the_full_synthetic_matrix` checks a synthetic split, the failure ID and invalid partitions. |
| G4 `COVERAGE.md` must name every row. | `test_row_table_matches_g4_review_and_s3_coverage` compares all 20 IDs and groups to the reviewed verdict. The three formal matrix and stability rows use the later S3 coverage rules. |
| G4 `red_baseline/RESULTS_red.json` must record the seven accepted mutations and two accepted controls. | `test_g3_review_escapes_are_rejected_by_current_audit` joins the G3 review by name to the current audit. The health and cache cases use the current raw fields. |
| G4 `FREEZE.json`, the binaries at its recorded paths, `f_matrix/` and sibling `scoring_s3/COMMANDS.sh` must support the formal verdict. The test pins both freeze and command digests from `FREEZE_S3.json`. | `test_formal_verdict_with_g3_matrix_and_installed_product` binds the verified G3 matrix, installed product and current tools to a unit run. The retained S3 command text has digest `a91a9120…`. The historical freeze requires `7f3dd400…`. |
| `occ_octomap_repair_2cm_20261031/s2_gen7/stage_rehearsal/o8/runs.json` must contain the original surface-hash holds and fail the upgraded judge. | `test_gen7_review_surface_hash_cannot_certify_an_o8_hold` applies a real injected review hold and isolates the missing raw content on a healthy control. |
