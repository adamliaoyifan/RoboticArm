# 2026-12-04 -- Consolidate external SDKs and robot assets

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User-authorized relocation of SDK_sample to third_party/huayan/sdk_samples, third_party/huayan_python_sdk to third_party/huayan/python_sdk, and robot_assets to third_party/robot_assets. Updated deployment launchers, SDK discovery, calibration default, offline asset resolver, current path metadata, ignore rule and layout documentation. Historical evidence remains unchanged. Moves are staged by git mv; subsequent reference/document edits remain unstaged. Existing unrelated changes preserved. No live robot or simulation execution.

## Verification

34 deployment parser/safety/fake-execution tests passed. All 99 pre-move files preserved; non-README hashes unchanged. Changed Python and shell syntax passed. Actual SDK auto-discovery/client construction and robot mesh fallback resolution passed. Initial mesh probe used an incorrect filename; corrected using actual inventory. No symlinks to old locations found in source, deployment or four root install prefixes.

## Pointers

- `third_party/README.md`
- `docs/architecture/workspace_layout.md`
- `docs/status/evidence/2026-12-04-third-party-layout/summary.json`
