# Frozen architecture evolution audit

Scope: `a068f91b708d31b329fe6110af6ae618242520af`, all 1,747 reachable commits.
The date directory is the audit start date; collection crossed local midnight.
This directory is evidence, not a new production audit service or dead-code judge.

- `baseline.json`, `refs.txt`, `commits.json`: initial identities and dirty state.
- `snapshot_manifest.json`: 2,519 regular files checked against the Git tree.
  `snapshot_location.json` records the temporary analysis copy and skipped link;
  the copy is never built, imported or treated as an installed product.
- `commands.json`, `supplement_commands.json`, `final_commands.json`,
  `boundary_commands.json`: 182 exact probes, result codes, raw stdout/stderr and
  hashes. Relative Git commands run at repository root; `rg` commands run in
  the materialized frozen snapshot. Six nonexistent-path discovery probes are
  preserved, not used as positive evidence.
- `probes/`: 66 successful source/contract blobs, 34 selected diffs, targeted
  histories, references and a separately captured worktree overlay. These are
  original bytes; `.gitattributes` prevents rewriting historical whitespace.
- `references.json`: literal source-reference leads, not a call graph or proof
  that dynamic or external consumers are absent.
- `function_inventory.json`: the four proposed private function ranges (105
  lines), excluding surrounding imports and module metadata obligations.
- `overlay_and_refs.json`: separate HEAD/worktree/current-prefix/backup facts;
  no process or ROS endpoint conclusions.
- `ledger.json`: 24 manually reviewed design units and eight prospective
  verification profiles. All removal variants remain `not_evaluated`.
- `verification.json`: actual artifact/document checks. `manifest.json` records
  durable file hashes, excluding itself. Raw evidence is not normalized.

Recheck durable audit identities from the repository root (no ROS required):

```bash
python3 docs/status/evidence/architecture_evolution/20261117/verify.py
```

The saved `collect.py`/`supplement.py` explain the original probes and
`build_ledger.py` encodes reviewed judgments; they write their output filenames.
Do not rerun collection over this frozen directory. To reproduce the searches,
materialize the declared Git revision in a new directory, only extracting
regular files/directories (the absolute `src/CMakeLists.txt` symlink is not an
analysis input), then run the saved argv with the equivalent recorded cwd and
new output paths. No installed packages or uncommitted source may substitute for
the frozen tree. The old temporary directory need not survive for `verify.py`.
