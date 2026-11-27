# O6 evidence retention result

PASS: retired all 16,009 classified files and retained every checked dependency.
The operation reclaimed 25,493,704,704 file-allocation bytes net of lossless archives
(23.743 GiB). New audit inventory is about 192.4 MiB;
the shared evidence tree decreased from 318.420
to 294.899 GiB at the final measurement. Shared-workspace allocation
changes are reported separately from attributable file retirement.

## Classification and preservation

- 13787 archive expansions: 178,049,024 allocated bytes; every file matched the
retained tar member SHA256. The existing replay command regenerates these
output directories. Nine source-expansion directories were covered.
- 2182 CPython cache files: 20,062,208 allocated bytes; matching .py sources or
verified source archives remain. Tracked and protected topics were excluded.
- 40 closed single-box PASS sensor bags: 27,168,161,792 allocated bytes retired
after creating 1,872,568,320 bytes of standard zstd archives. All 40 decompressed
byte streams match their original SHA256. See `cold_storage_index.md` and
`cold_archive_ledger.jsonl` for exact paths and restoration argv.

**Cold bags must be restored before historical ROS bag tools can read them.**
Their original manifests, metadata, results, identities and corrections stay
unchanged. No failed original3 bag, native replay control, G7 baseline, current
audit or active capacity_geometry_efficiency payload was retired.

## Verification

- 22 behavioral tests passed: active writer, path containment, symlinks, identity
change, protected path, full-plan refusal, ledger resumption/idempotence,
hardlink accounting, true zstd/SQLite round trip, corrupt archive and inventory.
- Dry-run 16009 eligible; apply 16009 deleted; verify 0 pending; second apply 0 deleted.
- 1006 retained proof files have unchanged identities/SHA256. G7 plus current
placement_feasibility, early_placement_review and ik_runtime_cost: 191218 files,
34,572,900,819 logical bytes, all original SHA256 unchanged.
- One actual cold bag restored into temporary storage: exact original digest,
7075 messages, topic rows and timestamp range unchanged, SQLite quick_check=ok.
- Original and retained complete inventories are separate compressed JSONL files.
The original manifests were not rewritten. `deletion_plan.json` and the durable
`deletion_ledger.jsonl` explain every retired path.

## Scope and limits

No simulation or scored run. Three unrelated same-user processes deny /proc
descriptor visibility; readable open candidates are refused, active/pinned
directories are excluded, and classified closed files are checked by complete
identity and content before retirement. Process existence alone did not veto
unrelated cleanup. No guarantee is claimed against an uncooperative concurrent
writer racing between a final inode check and unlink.

The first tool controls exposed an overbroad inaccessible-process refusal
(6 passed/11 failed); `tool_initial_failure.json` records that observation and its
correction. One plan preparation correctly refused a historical tar symlink;
`plan_failure01.json` records the correction to the existing in-root regular
archive target. Both happened before deletion.

Code and tool documentation: 849db48a35824b67de7942080d49433386a4c2a9.
