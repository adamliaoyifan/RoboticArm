# Tools, not product algorithms

Motion algorithms belong to [luggage_planning](../src/luggage_planning/README.md).
This directory owns commands for building, running and validating them.

| Directory | Purpose |
|---|---|
| [production](production/README.md) | Current build/run/install check, preparation and connection replay, diagnostics |
| [dependencies](dependencies/README.md) | Third-party dependency deployment |
| joint_operation | Historical request and fixed-witness regression using current planning APIs |
| st09_i | Historical ST09 compatibility/dependency proof; not the production entry |
| g3, ab, frame_migration_st09_* | Historical experiments and contract regressions; explicit archived inputs required |

Do not infer that a script is a live product entry because it is executable.
Historical fixtures remain useful regression inputs; archived scripts are not
fallback execution paths. See [workspace layout](../docs/architecture/workspace_layout.md).
