# Evidence retirement

`evidence_retention.py` retires an explicit reviewed list of regular files. It
does not classify data or infer permission from age, size, suffix, a failed run
or untracked Git status. Inventory and dependency inspection precede this tool.

Run `evidence_inventory.py --root ROOT --out inventory.jsonl.gz --summary
summary.json` to record every file/directory/symlink identity and allocated
bytes. Unique device/inode accounting avoids double-counting hardlinks. Optional
`--hash-prefix TOPIC/RUN` records SHA256 for a protected baseline. It does not
follow directory symlinks, and writes its temporary stream outside the evidence
tree. Create a fresh retained inventory after deletion; preserve the original.

Write a classification JSON with `protected_prefixes` and `delete` entries.
Each entry names a root-relative `path`, `category`, specific `reason`, and
`proofs`: retained root-relative files establishing reproducibility or preserved
replay coverage. Protect active runs, unresolved fault replay dependencies,
machine-consumed inputs, explicit retention pins and all required results.

```
python3 scripts/evidence_retention.py plan --root /absolute/evidence \
  --classification classification.json --out deletion_plan.json
python3 scripts/evidence_retention.py dry-run --plan deletion_plan.json \
  --ledger deletion_ledger.jsonl --out dry_run.json
python3 scripts/evidence_retention.py apply --plan deletion_plan.json \
  --ledger deletion_ledger.jsonl --out applied.json
python3 scripts/evidence_retention.py verify --plan deletion_plan.json \
  --ledger deletion_ledger.jsonl --out verified.json
```

The plan binds root device/inode, file device/inode/mode/size/link count/times,
SHA256, allocated blocks and dependency identities. Application validates the
whole plan first, then rechecks each file immediately before descriptor-relative
unlink. Directory symlinks and noncanonical paths are refused. Same-user open
descriptors and memory mappings refuse deletion. The operation assumes owners
keep classified files quiescent; Linux does not provide atomic unlink-by-inode
against an uncooperative writer. Other-user activity is outside the inspectable
process contract, so classify only owned closed evidence. Inaccessible processes
are reported in the plan/result as a visibility limitation. Their existence alone
does not veto unrelated closed-run cleanup. Protect active run directories and
any concrete run whose ownership/closure is uncertain; inspect known evaluation
processes before classification. Zombie processes own no descriptors and are skipped.

Each durable intent precedes unlink; each completion follows directory fsync.
Resumption accepts absence only with a matching plan's ledger. Unknown absence,
replacement, content/metadata changes, protection conflicts or changed retained
dependencies refuse. Do not edit a frozen plan to bypass refusal. Make a new
classification after resolving the cause. Keep original run manifests unchanged;
the new plan, ledger and retention inventory explain retired payloads.

Released allocation counts `st_blocks * 512` only for deleted last links with
no observed open descriptors/mappings. Directory blocks are excluded because
directories are retained. Shared-filesystem available-space delta is recorded
separately: concurrent activity can change it and it is not attributed entirely
to cleanup. A moved file is not a deletion. Hash retained replay dependencies
before/after and run the relevant read-only replay checks; retaining summaries
alone cannot establish replay completeness.

Behavioral controls: `python3 -m pytest -q scripts/test_evidence_retention.py`.

For closed cold bags without a direct online/test consumer, standard lossless
compression can preserve the complete original byte stream. Pass an explicit
JSON path list to `evidence_cold_archive.py --root ROOT --files files.json
--ledger archive_ledger.jsonl`. It creates adjacent `.zst` files, verifies the
decompressed SHA256 against the unchanged source and records both identities,
allocated sizes and exact restore argv. It never removes a source. Only after
these checks should original files enter a deletion plan with their compressed
counterparts as retained proofs. Restore before using historical bag readers;
the original manifests and their hashes stay authoritative after restoration.

### Identical files and inventories inside sealed cases

Use `evidence_objects.py` to keep one Zstd object per uncompressed SHA-256.
Keep the store and the JSONL receipts outside all sealed cases. Each receipt
records the relative path, mode, modification time, size and both digests.
A repeated path in different runs gets independent restored bytes. Only the
compressed object is shared. The tool never removes a source.

Run from the workspace root with the environment loaded. For closed inputs,
use a new receipt file for each batch. The example assumes shell variables
pointing to an existing evidence root, a separate store and a new ledger.

```bash
source scripts/setup/env.sh
/usr/bin/python3 scripts/evidence_objects.py pack --root "$ROOT" --store "$STORE" \
  --ledger "$LEDGER" run-a/observer/0/rays.bin run-b/observer/0/rays.bin
/usr/bin/python3 scripts/evidence_objects.py restore --root "$SCRATCH" --store "$STORE" \
  --ledger "$LEDGER" --prefix run-a
```

A directory prefix selects only its descendants in the supplied receipt.
Explicit file names work for both commands. Restore creates missing parent
directories and refuses to overwrite existing files. Set `--reserve-bytes`
to keep headroom for other work. After an interrupted batch, list the missing
files explicitly. For a full replay, combine restored files with the remaining
case contents and check the original inventory or acceptance seal. Offline
receipts never replace those checks. Any retirement still requires an explicit
retention plan and its approved evidence scope.
