# Project comprehension and handover audit

Base: ccff859c7501d203b9fa9aff43855de916d5b081, including separately recorded
pre-existing dirty state. Owner: reviews / codex / gpt-6.

Assess the cost to a strong engineer unfamiliar with this cell. Produce a
source-bound report, machine-readable structural inventory, specific findings
and a sequenced optimization proposal. No runtime refactoring, simulator,
hardware, deployment or historical-proof renewal is in scope.

Inventory every workspace-owned top-level src/package.xml package and its
Python/C++/IDL sources, excluding vendor, generated files and caches. Report
runtime/test/launch categories separately. Static imports, line counts, state
attributes and dynamic access are leads; inspect mechanisms and actual current
entry chains before calling a design confusing or overabstracted.

Trace complete-operation launch/prepare/execute, measured perception/map to
placement, and hardware/deployment/validation boundaries. Sample the largest
files plus high-coupling modules and contrast them with well-scoped modules.
Every actionable finding must name current file/line evidence, reader burden,
intentional safety/domain requirements, proposed change, risk and verification.
Historical names are not evidence of dead code. Time-to-understand ranges are
engineering estimates with assumptions, never measured onboarding results.

One deterministic static collection per frozen source set; preserve source
hashes, collection code, exclusions, parse failures and complete results under
docs/status/evidence/project_comprehension/20261118/. Validate counts and
finding pointers against those actual inputs, require zero unexplained parse
failures and input drift. Missing source or unmeasured human outcomes are
not_evaluated. No performance/reliability claim follows from this census.

Verify report/JSON cross-links and Git whitespace, then run the global
scripts/check_agent_contract.sh. Commit only this audit's files and write a
reviews role note with actual verification and remaining limits. Existing
dirty code, old plans and installed prefixes remain untouched.
