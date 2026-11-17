# 198 agent-document findings: repair and evidence limits

All 198 baseline findings across 118 files are dispositioned. The global
agent-contract check now exits 0 with no findings. This is document-format and
workflow-boundary verification, not ROS, motion or end-to-end product acceptance.
No packing policy or simulation was changed.

## Baseline and disposition

Baseline revision: `08e1d6aa7c9976b91f6f6b34775fb686e8dd395d`.
Approved implementation plan: `52f2ee55`. The captured dirty state contains
101 pre-existing entries; none is included as implementation work here.
The original 118 files and their SHA-256 digests are retained. The migration
changed 128 documents including 10 backlink-only documents; the normative
format/README and new task/report/tool files are additional governance work.

| Group | Baseline findings | Disposition |
|---|---:|---|
| Structure and names | 96 | Summary 21, Pointers 42, filenames 33 |
| Identity and status | 39 | Original combined fields/explicit task identity where available; conservative open/unknown otherwise |
| Task traceability | 58 | Existing events, open-task n/a, attributed excerpts or explicit unknown/not_evaluated |
| Queue/thread schema | 5 | One unique numeric ID; three stale done-thread replies removed; review request becomes question |

The 23 missing completion fields included 17 open notes, which use the existing
`completed_at: n/a` rule. Six done-note completion timestamps were recovered
from matching task Result events; the ledger identifies their exact snapshots.
Task timestamps were never substituted for original note-creation timestamps.
All 33 formerly time-less filenames now identify the actual migration time,
with original date/path and unknown note time explicitly retained.
Original blocked/superseded outcomes remain in body/history metadata; mapping
role-note status to open never upgrades a task verdict. Missing original
requirements remain not_evaluated, with attributed context rather than invented
requirements. The discuss thread remains authoritative for task lifecycle.

## Remaining historical unknowns

45 imported notes contain 54 explicit unknown metadata fields:

| Field | Count |
|---|---:|
| Original note time | 33 |
| Original role-note status | 9 |
| Model identity | 6 |
| Exact base revision | 2 |
| Execution start timestamp | 2 |
| CLI identity | 2 |

These are preserved information gaps, not recovered evidence or product passes.
Full reasons and searched sources are in imports.json and recovery.json.
Available per-path Git logs are recorded, including empty histories for ignored
notes. Adjacent authors, current agent identity, mtimes and commit times are
not used to fill unsupported facts. Identity recovered from an explicit Claim
is labelled execution owner, not independently proven note authorship.

## Common causes and prevention

1. Producers bypassed the existing schema: date-only filenames, combined
   metadata and nonstandard headings/statuses reached durable notes. The shared
   role-note validator now serves both global WF1 and scoped JSON diagnostics;
   tests exercise its actual shell entry. Existing rules are reused rather than
   duplicated in a new skill. Tool/registry changes are included in WF1 routing.
2. Historical records did not contain fields later required by the schema.
   Blind backfill would manufacture time/identity facts. FORMAT section 15 and
   the frozen, digest-bound import registry encode unknowns with per-field
   reasons while retaining every normal required field and heading. New notes
   cannot borrow a marker without a registered baseline identity.
3. Queue projection drifted from authoritative threads. Three reply rows still
   existed although each referenced thread was done; a manual ID and a review
   kind were outside schema. Repair preserves original rows/threads in evidence,
   removes only the stale projections, and keeps one non-runnable question.
   Mailbox, poller and scheduler refuse imported work/pass claims, including a
   synthetic forged Result. Normal lifecycle/freshness regressions still pass.

These controls prevent the demonstrated schema/projection errors when WF1 is
run. They do not establish the correctness of old product claims, prove every
future agent invokes the gate, or repair unknown historical facts.

## Verification and artifacts

- `bash scripts/check_agent_contract.sh`: exit 0, zero findings.
- `python3 -m unittest discover -s scripts/agent_contract -p 'test_*.py' -v`:
  six methods pass, including eleven note cases, five migration refusal cases,
  real claim/dependency/poller/scheduler rejection, preview/apply/idempotence.
- Existing lifecycle, mailbox freshness and scheduler/poller freshness smoke
  scripts: all three exit 0.
- `scripts/validation/gate_controls.py`: 11 declared real-entry controls pass
  (2 healthy, 9 negative); exact exit/verdict/named reason checked, subjects
  unchanged within the control campaign. Synthetic fixtures remain synthetic.
- Original digest, 33 rename destinations, new evidence links and recorded
  output integrity checks: no problems. Full frozen after-state preview: zero
  proposed changes. Subsequent own lifecycle updates are intentionally separate.
- `git diff --check`: required for the task's staged/final change before close.

Every offline case is finite coverage, not a measured success-rate improvement.
Implementation commit: `8507ccaea9e427acd6772ced12e611601f7f091e`.
One initial global run exposed a routing kind error in this task's own thread;
it was corrected with a schema-correction event. A strengthened test initially
asserted the wrong public reason text although the dependency was correctly
refused. Both development observations are retained in development_probes.json.
Staged whitespace also exposed four old blank EOFs, normalized only in live
backlink documents; exact negative-control input bytes were preserved.
No scored product run was consumed.

Evidence bundle: `docs/status/evidence/agent_contract_repair/20261117/`.
Use ledger.json for the 198 individual dispositions; imports.json for unknown
facts; renames.json for paths; originals/ and sources/ for preserved bytes;
verification.json, controls_run/result.json and integrity.json for checks.
The reviewed migration plan carries exact before/after bytes; its CLI refuses
source drift and rename collisions, defaults to preview and is idempotent on
matching output. Empty synthetic git-init metadata is excluded with an explicit
capture/replay note; all consumed Markdown and copied checker code is retained.
