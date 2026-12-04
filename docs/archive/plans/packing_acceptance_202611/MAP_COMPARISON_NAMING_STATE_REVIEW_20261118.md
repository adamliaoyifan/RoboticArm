# Explicit map comparison names and detector state review

User scope: retain current module structure; rename the two ambiguous map
comparisons, clarify comments and aligned README text; answer how detector
state checks and 93 self attributes are actually organized. Base revision:
5282f166d204a3f2ef3adc1d4ec0da32651519bc plus preserved unrelated dirty state.

Rename source.same_planning_content to same_planning_source_identity, and
snapshot.same_planning_content to same_native_collision_content. Migrate every
current source consumer and focused test. Keep comparison fields, outcomes,
freshness policy, serialized evidence keys and wire schemas unchanged. Historical
reports/archives remain named for their recorded revision. Explain both functions
in luggage_mapping README; align any current README reference found by search.
Do not split modules or change detector behaviour or numeric constants.

Acceptance: source-bound inventory classifies each of 93 written self attribute
names exactly once, records first assignment and writing methods, and distinguishes
ROS handles, component instances, configuration and mutable data. Syntax branch
counts are not claimed as semantic state-machine counts. Inspect representative
identity, age, join, callback-token, boundary and literal-policy checks before
classifying their purpose. No new correctness/race claim without evidence.

Freeze and run the existing mapping tests plus standalone planning, runtime
constraint reuse and G snapshot-port unit tests once before and once after.
Require equal test identities/outcomes with zero failures/unexpected skips; store
pytest intermediate data under the task evidence directory. Native-owner tests
are import-migrated only; do not start native processes, ROS nodes or simulation.
AST comparison after reversing only the approved identifier renames/removing
docstrings must show unchanged executable logic in changed Python files.
Current call sites use only the explicit names; any remaining old spelling must
be a preserved evidence field or historical record, not a callable. Document
links, Git whitespace and agent contract must pass.

Evidence: docs/status/evidence/map_comparison_state_review/20261118/.
Deliver source changes, aligned docs, classified machine-readable inventory,
source-bound explanation, eng role note, scoped commits and lifecycle closure.
Installed-byte and live-chain qualification are outside this rename/review.
