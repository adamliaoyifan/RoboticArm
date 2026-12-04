# 2026-11-14 -- bounded pre-pick connection repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-CONNECTION-REPAIR
- base_revision: 04ac2d93a4dc38da0f4e26c7228db74d164b9920
- started_at: 2026-11-14T14:14:13.411910+08:00
- completed_at: 2026-11-14T14:34:09.910831+08:00

## Summary

Generalize measured original-scene partial repair before grasp/issuance.

## Requirement

Frozen LOADING_S3_CONNECTION_REPAIR_20261114: bounded guide/repair, full original
O/unknown/static/payload hard validation, no constrained crossing bypass.

## Changed

- Added connection_guidance, geometric_check and connection_repair modules.
- Injected bounded repair only into unconstrained internal ApertureRouter edges; prepare defaults enabled/2 attempts.
- Updated planning README and normative production orchestration; no perception/map/margin/release edits.

## Verification

- `scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py src/luggage_planning/test/test_connection_repair.py src/luggage_planning/test/test_joint_operation_connection.py src/luggage_planning/test/test_connection_completion.py -q`:66pass.
- `scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261114/build66`:pass12packages,7.065s,unchanged inputs.
- `scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output docs/status/evidence/loading_tolerance_go/20261114/install66.json`:247checks pass.
- `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/s3_connection_repair/gate.py source source01`:22groups pass,source stable.
- Native01:4 geometric checks produced expected positives/collision negatives; replay fixed-array NumPy scalar input rejected before first connector request. Failure preserved; native children exit0/workers joined. Diagnostic harness converts to native float for fresh native02; product unchanged.
- `gate.py installed installed01`:22groups/1277checks pass,0failure/error/skip;2499installed byte comparisons pass.
- `native_case.py --output .../native02`:stored2809state positive and unsafe O/payload/ULD negatives pass; exactly2new repair attempts:incomplete17.795s,success11.446s/5781states in original704objects+payload; nominal control success1.235s. Native children exit0,worker joined.
- `review.py`:pass finite component;whole_operation_ready=false. Agent contract191old issues,0new;git diff --check pass.
- Read-only auditor first rejected a noncanonical CDR reserialization hash; typed equality/rebuild review preserved, raw capture hashes and echoed identities remain checked. No product change.

## Result

- pass at `ac45f3b73a858d2ca534e21bda43edba3dd03275` for bounded geometric repair component only. Current full-model O three-box and G lifecycle qualification remain open.

## Pointers

- docs/plans/LOADING_S3_CONNECTION_REPAIR_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/s3_connection_repair/
