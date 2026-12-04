# S2 pre-pick target-preserving candidate recovery

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-PREPICK
- base_revision: ebd2bb97a0134999e145e9aa0d79a7b99e18e808
- authorization: existing approved pre-pick point changes, fixed post-seal attachment

## Scope

Preserve a desired placement before changing locations: try another observed
contact at the same target and retain native branch/opening search. Group already
admitted orientations at exactly the same centre before another position. Do not
invent an unadmitted rotation or move target XYZ. No post-seal behavior changes.

The current implementation proposes only one supported centre per each of two
directed headings. Add bounded diverse centres from the measured support grid.
First proposal retains current target-hint backprojection exactly; later proposals
rank by greatest distance to already selected centres, checking the same complete
physical-footprint gate. No unseen cells filled; no geometric/quality margins
changed. All actual contacts still require frozen perception quality and full
native trajectories.

Expose max_contact_proposals_per_direction as a search-work parameter (1..4,
default2). Total geometric tests per heading remain max_center_checks (default256).
Evaluate primary two-heading quality batch first; query alternate contacts only
when the candidate generator is resumed after their failure. Existing global
native candidate cap16, branch caps and request deadline remain authoritative;
exhaustion is SEARCH_INCOMPLETE, never UNREACHABLE. Retain explicit cap trace.
This does not guarantee exhaustive recovery or claim speed/success improvement.

## Acceptance matrix

One pass per deterministic unit (AND conformance, no product reliability claim):
- Four placement headings 0/90/180/270: primary unchanged, <=configured distinct
  contacts, all complete physical footprints observed, every actual accepted
  contact tied to original quality acquisition.
- Internal missing support never authorized by diversity; insufficient support
  yields no successful proposal, never inferred fill.
- Total centre checks <= max_center_checks per direction, even after exhaustion.
- Exact-position grouping preserves each Transform and heading; no coordinate
  quantization or invented rotation; original position priority stable.
- Real generated prepare RPC: force first contact's endpoint refusal, restore
  healthy native endpoints for the next contact. Bound place target unchanged,
  second candidate uses a different measured contact, complete certified plan
  returns. Failure injection and original native requests/response remain archived.
- Both primary headings rejected: alternate centre attempted at same target before
  later positions. Scripted endpoint fault tests prove ordering and native healthy
  backend proves resulting plan, not real-world frequency of the injected failure.
- Existing native preparation, candidates, planner/contact tests pass. No movement,
  vacuum, map commit, fallback to GT or latest-frame substitution.

## Procedure and evidence

Use existing scripts/production/run.sh and test_source.py. Focused modules:
test_joint_operation_candidates.py, test_joint_operation_contacts.py,
test_joint_operation_planner.py and the full real native preparation module.
Native executables/ROS domain175 are the same installed endpoints as S2-INPUTS.
Freeze exact per-run command/environment and owned source hashes in fresh
s2_prepick_* preflight/result files before verification. Keep initial test failures.
Evidence captures the failing candidate + native request/scene + next accepted
candidate and complete final plan, max512MiB suite/64MiB per failed unit, no overwrite.
Archive original model/geometry and source dirty list; require zero source drift,
all native exits0, complete boundary capture and actual teardown. A missing
required capture or untriggered recovery case is incomplete, never pass.
Production build and installed parity follow the owned commit. Whole-model O
regression remains a later S2 integration gate, not proven by the synthetic robot.
