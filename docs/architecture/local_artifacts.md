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

New builds use [the unified layout](workspace_layout.md):
`artifacts/production/{build,install,log}`. The following inventory describes
pre-migration local installations, not the new build defaults.


| Directory | Role | Current production dependency |
|---|---|---|
| install-production | Build output of scripts/production/build.sh | Required in the workspace being run; rebuildable, not source |
| install | General older colcon overlay | Not sourced by production/run.sh |
| install-mo | Historical MoveIt/M3 experiment overlay | Old scripts/st09_i/s5_m3_run.sh references it; not current production entry |
| install-st09 | Historical ST09/M3 isolated overlay | Old replay/dependency scripts reference it; not current production entry |

There is no top-level install-09 directory in the audited workspace; install-st09
is the likely intended name. Main workspace observed sizes were146/564/532/105
MiB as du human-readable approximations for install/install-production/install-mo/
install-st09. These are not unique reclaimable-byte estimates.

Production run.sh clears inherited overlay variables, sources ROS Humble, then
only its selected production prefix local_setup.bash. The audited main and canonical
production prefixes have no symlinks resolving through install-mo/install-st09.
A historical docstring in sim_world.launch.py still mentions install-st09, but
asset lookup uses get_package_share_directory, not that hardcoded directory.

Directory name/existence does not establish build freshness: the tested current
prefix is in canonical-phase-geometry-20261202. The root workspace and other
worktrees can contain older installs. Use the matching build receipt and
scripts/production/check_install.py before execution. Semantic model/dependency
assets remain separately inventoried local prerequisites; a code-only checkout
is not a complete self-contained historical replay bundle.

No install directory was deleted. Before future reclamation, check running
processes, source/model symlinks and exact historical replay contracts. Historical
consumers are distinct from the current production chain.
