# Architecture evolution and removable historical debt audit

- owner: eng / codex / gpt-6
- base_revision: a068f91b708d31b329fe6110af6ae618242520af
- scope: all 1,747 commits reachable from the frozen HEAD; other local refs are inventory only
- implementation_scope: analysis, evidence and role/lifecycle documentation only

## Requirement

Trace current architecture to the historical problems and deliberate tradeoffs
that introduced it. Distinguish intentional live design, inherited migration
debt, obsolete workarounds, research tools and unproven hypotheses. Identify
specific safely removable units with remaining consumers, blockers and a
concrete verification procedure. Do not remove runtime code or change policy.

## Acceptance

One offline audit of the frozen local history and source snapshot; no simulator,
hardware, service or network action. Record exact HEAD, local-ref inventory,
dirty overlay, commands and source hashes. Index all reachable commit subjects;
inspect selected original diffs and current producer/consumer boundaries. Do
not equate a subject hit, absent static import, test-only use, or date with proof
of dead runtime behavior. Record missing evidence as not_evaluated.

Deliver a Chinese report, a machine-readable case ledger, a history timeline and
raw bounded probes under docs/status/evidence/architecture_evolution/20261117/.
Each removal candidate must have a source-established historical purpose,
present implementation/consumer evidence, disposition, risk and exact affected
verification commands or an explicit missing test requirement. Distinguish
HEAD, existing uncommitted work and installed/runtime state. Cover orchestration,
planning, geometry/frames, perception/map ownership, ROS migration, build/install
identity and workflow/evaluation boundaries.

For the documentation artifact, require ledger schema/commit/path/hash checks,
all referenced proof files present, no contradictory removal eligibility,
git diff --check for task paths, and the global agent-contract checker exit 0.
These are AND conditions for this one audit artifact, not a product reliability
estimate. No product acceptance is claimed. Preserve failed checks before
correction. Commit only task-owned files and close the lifecycle with evidence.
