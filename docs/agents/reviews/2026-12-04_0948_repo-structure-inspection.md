# 2026-12-04 -- Repository structure inspection

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only structure inspection at HEAD `6ec699e2`, with pre-existing staged and unstaged changes. Git index lists 17 src package manifests (14 direct, 3 vendor), 80 tests files, 409 scripts files and 10049 docs/status files; these are index counts, not physical counts. Vendor contains COLCON_IGNORE. Literal $PWD, src/CMakeLists.txt and root libignition-rendering-ogre.so are absent. aidlc is ignored. Tracked dirty entries total 3056, including 3026 unstaged deletions, so index counts must not be presented as existing disk files. No recursive evidence inventory or disk-size measurement was performed.

Existing layout contract already chooses standard build/install/log per worktree, third_party for external dependencies and docs/diagrams for maintained diagrams. Historical deployment remains independently buildable. Proposed bulk moves need reconciliation with those contracts. No source, assets or generated outputs changed; this note is the only write from this inspection.

## Pointers

- `docs/architecture/workspace_layout.md`
- `docs/architecture/local_artifacts.md`
- `README.md`
- `.gitignore`

## Follow-up -- Documentation and dependency grouping

User asked which directories belong under docs and why vendor assets are split. Direct inspection found docs/diagrams absent, diagrams containing one maintained HTML, docs/research containing two local documents, and research containing executable experiment code plus step-bpp-topk with its own .git. Recommend diagrams -> docs/diagrams; retain experiment code outside docs, optionally rename docs/research to docs/technical-notes. Group external SDK samples and retained robot source assets under third_party with explicit provenance and distinct runtime/sample/assets subdirectories. Keep src/vendor as the ROS-package build boundary unless discovery is explicitly redesigned; its current COLCON_IGNORE means presence does not establish default build participation. Robot assets README describes retained ROS 1 source assets, not a general dependency library. Existing workspace_layout.py referenced by the architecture document is missing in this checkout; desired layout and implemented state differ. No moves executed.
