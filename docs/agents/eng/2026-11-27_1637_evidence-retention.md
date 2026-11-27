# 2026-11-27 -- O6 evidence retention

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CAPACITY-GEOMETRY-20261127
- subtask: O6
- base_revision: 4d6571200c663938f47903bb27e7f960d8e4f101
- started_at: 2026-11-27T16:36:34+08:00
- completed_at: 2026-11-27T17:04:54+08:00

## Summary

Inventoried 2,213,040 evidence entries, classified and retired all 16,009 approved
files. File allocation decreased by 23.743 GiB after retaining lossless cold
archives; the full evidence tree measured about 23.52 GiB smaller after new
inventory/ledger evidence and concurrent workspace activity. G7 and current
placement/early-decision/IK audits retain all 191,218 checked file digests.

## Requirement

Implement the O6 portion of the root-owned Q-20261127-1 claim, exact plan
44596440bf00bef58232c8f0c57556c11317a378. Preserve original manifests,
active/baseline/fault evidence, actual dependencies and explicit retention pins.
Delete only justified reproductions or uncompressed copies after lossless cold
storage validation. No simulation, scored trial, product modification or blanket
age/size/failed/untracked deletion.

## Changed

- `scripts/evidence_inventory.py`: full identities, inode-deduplicated allocated
  size and optional protected SHA256 without following directory symlinks.
- `scripts/evidence_retention.py`: explicit immutable plan, dependency hashes,
  in-use/identity/containment controls, durable deletion ledger and idempotence.
- `scripts/evidence_cold_archive.py`: standard zstd copies, source/compressed
  identities, streamed round-trip check and exact restoration argv.
- `scripts/evidence_retention.md` and three focused behavioral test modules.
- O6 evidence includes unchanged original inventory, new retention inventory,
  immutable deletion plan, deletion ledger and cold storage index. Five closed
  historical coverage1 runs carry new COLD_STORAGE.md notices; their original
  manifests remain untouched. Historical bag readers require restoration.

## Verification

- `python3 -m pytest -q scripts/test_evidence_retention.py scripts/test_evidence_cold_archive.py scripts/test_evidence_inventory.py --tb=short`: 22 passed.
- `python3 scripts/evidence_retention.py dry-run --plan docs/status/evidence/capacity_geometry_efficiency/20261127/cleanup/deletion_plan.json --ledger docs/status/evidence/capacity_geometry_efficiency/20261127/cleanup/deletion_ledger.jsonl --out docs/status/evidence/capacity_geometry_efficiency/20261127/cleanup/dry_run.json`: 16,009 eligible.
- Same command with `apply` and `applied.json`: 16,009 deleted, 27,366,273,024 last-link allocation bytes released. Cold archives retain 1,872,568,320 bytes; net 25,493,704,704 bytes.
- Same command with `verify` and `verified.json`: zero pending, 1,006 retained proof files unchanged. Repeated `apply` with `idempotent.json`: zero deletion.
- All 40 cold streams restore to the exact original SHA256. One actual bag
  restored to temporary storage retained 7,075 messages, topic rows, timestamp
  range and SQLite quick_check=ok; temporary restore removed after checking.
- `protected_after_verification.json`: 191,218 original file digests unchanged
  over 34,572,900,819 logical bytes. G7/current placement/early/IK directories
  excluded from every deletion category.
- Initial global /proc visibility refusal and a historical tar-symlink proof
  refusal are preserved in tool_initial_failure.json and plan_failure01.json;
  both preceded deletion. Three unrelated inaccessible process descriptors are
  disclosed; active directories and concrete closed-file identities were checked.

## Result

PASS at `849db48a35824b67de7942080d49433386a4c2a9` for tooling and the completed
O6 qualified-file retirement. No claim of whole-library replay availability:
the five closed cold bag runs require standard zstd restoration first. Root
retains lifecycle ownership of the unified O1-O6 task.

## Pointers

- `docs/status/evidence/capacity_geometry_efficiency/20261127/cleanup/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/cleanup/summary.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/cleanup/cold_storage_index.md`
- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
