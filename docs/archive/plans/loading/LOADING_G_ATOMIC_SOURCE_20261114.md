# Atomic G operation-source capture — generation 1

Parent LOADING-TOLERANCE-GO-20261113; subtask G-ATOMIC-SOURCE;
depends G-DECLARATION-ADMISSION; base/plan revision2a11274142ac4d55e1c1ef492a8cc7f50b3cb06b.

## Evidence and intended behavior

G full-model01 first carry completes; before place_release CURRENT summary fails
SNAPSHOT_IDENTITY_MISMATCH. g_full_model/reproduce_summary_race.py reuses actual
request with analytical owner inputs: stable OK, one intervening measurement
before source qualification reproduces failure. Live scheduler not recorded,
so exact scheduling attribution remains inferential; structural race is proven.

Atomically acquire selected query and bind simultaneous lifecycle evidence under
Store transaction ownership. Release write lock before summary serialization/
dense pages. Every returned source belongs to its pinned immutable query; never
attach later lifecycle to older data. Explicit stale token requalification still
refuses. Reset invalidates old epoch; unknown/pending/unconfirmed/inconsistent
sources refuse. Query retention/age/content refresh gates remain unchanged.
No runtime retry, collision change, observed-stamp refresh or perception edit.

## Deterministic acceptance

Existing500test+22subtest selected regression passes source and installed. Add
behavioral tests: declaration/measured sources x released/retained response,
with measurement interleaved at immutable summary boundary; all4 return OK with
old source/query binding, latest snapshot reflects update, no leaked token after
caller release. Controlled writer thread must reach transaction-lock acquisition
between query opening and source qualification and remain excluded until pair is
bound; writer can complete while summary reads run (lock not held over reads).
Test source invalidity failure resource cleanup for new tokens and caller-owned
retained tokens, release_after_query true/false. Existing stale-token, reset,
identity/config/pending and measured-age cases still refuse as before. Include
plain summary without operation-source unchanged. Negative tests prevent success
by simply dropping identity validation. Minimum one sample per deterministic case;
missing tests not_evaluated; zero failures/errors/skips. AND gate for finite
contracts only, not probabilistic performance or reliability.

Source replay of original CURRENT request after binding interleaving must pass,
while direct requalification of genuinely old token still fails. Preserve old
reproducer/version/output; new files only. Freeze runner/test list before tests.
Use g_atomic_source/run_tests.py source source01; production/build.sh --evidence
.../20261114/build80; runner installed installed01; qualify.py. Runner through
scripts/production/run.sh /usr/bin/python3. Source/install owned runtime identical,
all build inputs stable; exact owned commit only, preserve foreign changes.

## Evidence and dump matrix

Root docs/status/evidence/loading_tolerance_go/20261114/g_atomic_source/.
T0 revision/dirty/config/exact command/origins/timing/JUnit/build/install checks.
T1 query open/source bind/writer attempted/writer complete/read/release events,
query identities/source stamps and verdict. T2 every failed assertion captures
exact generated requests/responses, complete analytical fixture/source archive,
thread event ordering and traceback; one transaction plus one concurrent update
window, no sleeps used as ordering proof. Test thread bounded5s joins and always
unblocked in finally; no live Gazebo. Total2GiB,128MiB/attempt, retained failures
with fresh attempt names. Replay via exact runner; missing CDR/event evidence
means incomplete. No timing speedup claim. Full-model01 failed artifacts remain.

After commit, supersede G-FULL-MODEL with generation2 and new frozen three-box
run. Do not declare parent complete from this component or prior O witness.
