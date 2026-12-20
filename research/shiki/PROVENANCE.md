# Shiki import provenance

This snapshot was exported on 2026-12-05 from the Package Loading checkout on
the Jetson. The source checkout was on branch `main` at
`f6193bfbe98770b172b458c4fb46fdcdfccf6aab`, with additional working-tree
edits and untracked project source files included. The source repository is
[hhhappyshow/pacake_loader](https://github.com/hhhappyshow/pacake_loader).
[Source attribution](THIRD_PARTY.md) covers inherited components. The existing
`source_manifest.json` documents the earlier source export and dependency
references.

The import includes S20 RGB-D acquisition and preview, custom and MoveIt
planning, deployment entry points, and the checked-in or local text summaries
under `records/S20`. Set up the Jetson-specific dependencies described in the
[deployment README](README.md) separately. The import excludes run outputs,
camera captures, model weights, compiled SDK dependencies, and the Jetson-local
symlink to the external Newton runtime.
