# Third-party dependencies and asset sources

This is the canonical non-ROS dependency root; do not create a parallel
`thridparty` directory. Product planning code lives in `src/luggage_planning`.

- `python/pydeps-frozen/`: local, ignored Python runtime dependencies for the
  semantic node, provisioned by `scripts/dependencies/deploy_python_deps.sh`.
  Preserve `DEPLOYED.json` and use explicit paths for historical frozen runs.
- SDK and asset directories: retain their upstream source/license/provenance.
- ROS packages built by colcon remain in `src/vendor`; their build discovery
  differs from these non-package dependencies.

Generated binaries, build logs and installed ROS packages belong in
the workspace `build/`, `install/`, `log/` directories, not here. See
[workspace layout](../docs/architecture/workspace_layout.md).
