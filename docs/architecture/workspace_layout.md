# Workspace layout and ownership

Source organization follows responsibility; experiment names do not create
product modules. Planning algorithms stay in `src/luggage_planning`.

```text
src/                         ROS product packages and selected ROS vendors
scripts/
  production/                build, run, install checks and offline experiments
  dependencies/              third-party provisioning
third_party/
  python/pydeps-frozen/       local frozen Python dependencies (ignored)
  ...                        external SDKs/assets and their provenance
artifacts/                   generated, local, ignored; never source
  production/
    build/                   colcon/CMake intermediate output
    install/                 installed runtime packages
    log/                     colcon build logs
  ...                        future explicitly named non-production builds
docs/                        documentation
  diagrams/                  maintained explanatory graphics
  status/evidence/            local immutable experiment evidence
```

Build/run commands remain `scripts/production/build.sh` and
`scripts/production/run.sh`. Python consumers and the shell launcher resolve the
same paths through `scripts/production/workspace_layout.py`. New builds never
select a root-level old installation merely because it exists. Install checks,
native replay executables and simulator library paths use the same new prefix.
The source algorithms, ROS interfaces, planner parameters and constraints are
unchanged by this layout migration.

## Existing workspaces and frozen runs

`build-production`, `install-production`, `log-production`, generic `build`,
`install`, `log`, `install-mo` and `install-st09` may remain in existing
workspaces. They are historical generated outputs, not competing module owners.
Do not move CMake/ament installations by filesystem rename: generated files may
embed absolute paths. Rebuild into the new prefix, verify installation identity,
and only then retire old outputs after checking users and historical contracts.
Frozen tests continue with the runner/source revision recorded by their receipt.
This refactor does not recertify an old installation at a new location.

The primary workspace also contains a literal `$PWD/install-st09` directory.
Its name contains unexpanded shell-variable text; it is not a supported output
path. Its creator and contents have not been established as disposable. Preserve
it locally pending provenance/consumer checks; no current build entry uses it.

The primary workspace can still be on an old branch while a worktree contains
current code. Do not reset that checkout or rewrite another agent's files to
make its directory listing resemble current master. Historical local records
remain in their original evidence tree.

## Dependencies and documents

`third_party` is the canonical spelling; do not add `thridparty` or another
parallel dependency root. It is separate from generated installations. Python
packages are deployed to `third_party/python/pydeps-frozen`; semantic nodes alone
receive this prefix. Existing frozen runs may explicitly pass their old prefix.
No fallback to mutable user-site Python packages is introduced.

`src/vendor` is reserved for dependencies built as ROS packages. These packages
cannot simply be moved outside colcon discovery without updating their build
contracts. The separate deployment workspace remains independently buildable.

Maintained HTML diagrams live in `docs/diagrams`. Raw plots and run-specific
outputs stay with their evidence, not in a new top-level diagrams directory.
Build logs belong to artifacts; experiment evidence still belongs to
`docs/status/evidence`. Do not combine their retention or deletion policies.
