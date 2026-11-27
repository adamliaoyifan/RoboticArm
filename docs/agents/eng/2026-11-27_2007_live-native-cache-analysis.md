# 2026-11-27 -- Completed coverage1 native cache analysis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CAPACITY-GEOMETRY-20261127
- subtask: O1-O6
- base_revision: 6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd
- started_at: 2026-11-27T20:03:22.588615+08:00
- completed_at: 2026-11-27T20:08:12.144375+08:00

## Summary

Root delegated read-only extraction from completed coverage1 while original3
remained live. The preserved responses demonstrate O4 cache use: 1,758 hits in
1,777 recorded IK responses; all warm decode/build times are zero. Local and
connection diagnostics have no O4 cache fields. No live gain is inferred from
the offline 97.045% scene-preparation reduction.

## Requirement

Use completed runtime/prepare boundaries and original native CDR responses;
split Atlas, aperture, local and connection consumers; expose missing fields,
retain scripts/input hashes, and verify the installed implementation identity.
Do not read the large metrics stream, run native/ROS/simulation, or modify frozen
engineering/product evidence. Only this role note and the new analysis directory
are written.

## Changed

- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/analyze.py`: stored/raw CDR SHA and size checks; request occurrence joins; model/scene identity; actual diagnostics and timing distributions.
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/rows.jsonl`, `summary.json`, `input_manifest.json`: 1,988 response rows and 5,799 hash-bound read inputs.
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/write_report.py`, `REPORT.md`, `artifact_manifest.json`: report, explicit scope and final output identities.
- Preserved first extractor source/log/manifest: two connection IDs repeat 16 and 2 times; the corrected extractor joins ordered occurrences and verifies snapshot/model/scene identity.

## Verification

- `/tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh /usr/bin/nice -n 19 /usr/bin/python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/analyze.py`: completed, no ROS initialization or RPC; exact CDR request and response identity checks pass.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/write_report.py`: generated report after checking response-row and summary SHA bindings.
- Atlas: 51 responses, 32 hit / 19 miss, scene build total 0.708398 s; all 19 scene hashes have one observed miss. Aperture: 1,726 responses, all hit, decode/build zero; each scene was previously built by an Atlas request.
- One aperture request has no recorded response; its terminal is CANCELLED_OR_DEADLINE. No result/cache/time imputed. First Atlas cold request used budget 0.2 s, took 0.367458 s and returned incomplete DEADLINE_OR_CHECK_CAP.
- Local: 19 responses, elapsed total 4.960466 s. Connection: 192 responses, elapsed total 451.590854 s, pipeline total 437.241759 s. No separate scene_build/cache fields in these two consumers. Overlapping timers are not summed.
- Root whole_preparation 604.056608 s; Prepare response 607.471053 s. Boundary intervals and native response elapsed remain separate; no old/new live counterfactual.
- Runtime package prefix, frozen install02/bundle binary hash and four native source identities agree with reviewed product 6ca6abfb and offline-tested O4 source. Actual response cache signatures are present. No process-memory capture is claimed.

## Result

PASS for the delegated observational analysis of product
`6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd` (O4 implementation
`4dc7b23101b96751338c0080ab6f733c7748a76d`). This does not authorize a new live run,
certify mixed-case capacity or estimate end-to-end speedup/reliability.

## Pointers

- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/input_manifest.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_live_cache/artifact_manifest.json`
