# Offline candidate diagnostics for R1948

Run `bash scripts/g10_planes/f05a/verify.sh --phase live --parent "$G6_PARENT" --out "$out/live"` from the installed candidate workspace after the v3 input preflight. Use the same interface with separate output directories for unit, perf and rollback. The launcher needs bubblewrap, CPU cores 2 and 3, and an installed observer. The parent and baseline paths come from G6_PARENT_ROOT and G6_BASE_ROOT.

The sandbox restores the native checkpoint and decodes two detection frames. The directed native verdicts stay in A.csv.gz and B.csv.gz. Each case's NPZ stores the first native ID per footprint, the peak window in grid coordinates, body clearance, legal and retained masks, and per-plane coverage. The fixed-height JSONL preserves actual admission diagnostics. Only accepted verdicts can enter the accepted list.

The two planes share a proposal height on this archive. Coverage uses separable fractional cell overlaps. Tables in result.json use unrounded thresholds and nine-decimal sorting. The optimistic table is a sensitivity check. Each primary winner has a support report and a central section. Release clearance and physical load capacity remain unevaluated. The historical comparison lists losses in native order with the first changed volume slice.

After production finishes, score.py reads archived references. Run `bash replay.sh placement` inside the phase output to rescore. The performance summary pairs native query time and native peak RSS. The elapsed file measures the additional fixed-height path from bound inputs to written tables.
