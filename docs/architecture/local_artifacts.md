# Local artifacts and code publication

The source repository publishes code, configuration, tests, required tracked
robot/simulator assets and architecture documentation. Experiment evidence and
agent/status/plan/research records stay local under their existing paths. Git
ignores do not remove previously tracked objects: the 2026-12-02 publication
exports the current code tree onto the previous remote master, retaining the
complete original development history in a local backup reference. No experiment
bytes are deleted or compressed by that publication. Do not push backup refs
with --all or --mirror.

## Installation ownership

New builds use [the unified layout](workspace_layout.md): `build/`, `install/`,
`log/`, resolved by `scripts/production/workspace_layout.py`. The primary
workspace retired its pre-migration prefixes on 2026-12-04 (`build-production`,
`install-production`, `log-production`, `install-mo`, `install-st09`) after
`scripts/production/build.sh` rebuilt into the standard prefix and the install
check passed. Other worktrees may still hold copies; they are historical
generated outputs, not build inputs.

An install tree keeps files from earlier builds, so a prefix that predates the
current source fails the install check (`retired module escapes installed
package`). Rebuild into an empty `install/` rather than renaming an old one.
Production `run.sh` clears inherited overlay variables, sources ROS Humble and
then only the standard prefix. Directory name or existence does not establish
build freshness: use the matching build receipt and
`scripts/production/check_install.py` before execution. Semantic model and
dependency assets remain separately inventoried local prerequisites; a
code-only checkout is not a self-contained historical replay bundle. Frozen
runs keep the prefix recorded in their receipt; retiring a prefix ends replay
of the runs that recorded it.
