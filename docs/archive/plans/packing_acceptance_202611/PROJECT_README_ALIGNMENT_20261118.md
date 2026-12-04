# Current-route README alignment and design discussion

User authorized documentation/comment corrections and discussion of remaining
comprehension findings. Base: 41f80627, plus preserved pre-existing dirty state.
No runtime refactoring, renaming, geometry/config change, simulator or hardware.

Update root/docs entry navigation, planning default/profile explanation,
observer scope and active-scene export example, deployment environment scope,
current context orientation, and the outdated solver/oracle height comment.
Correct nearby outdated geometry-authority wording when directly encountered.
Keep historical evidence explicitly dated; implementation support does not
establish backend or hardware qualification. Preserve all existing unrelated
dirty edits.

Discuss first principles: necessary coordination versus hidden mutable state,
file split versus dependency boundary, conditions for leaving code as-is, and
when names/docstrings suffice. No speculative module split is authorized.

Acceptance: all new/changed local navigation targets and example input paths
exist; effective default/profile/CLI behaviour agrees with actual resolver;
the documented export command runs offline against the active scene; changed
Python has identical executable AST after removing docstrings; fixed height
description agrees with current v4 and retained v3 shim. Zero runtime policy
changes. Use existing focused profile/launch tests where practical; no new
product tests for documentation. Git whitespace and agent document contract
must pass. Preserve exact checks, inputs/revision and results under
docs/status/evidence/project_readme_alignment/20261118/.

Deliver updated docs, a concise source-bound discussion note, an eng role note,
scoped commits and task closure. Human onboarding and live qualification remain
not_evaluated.
