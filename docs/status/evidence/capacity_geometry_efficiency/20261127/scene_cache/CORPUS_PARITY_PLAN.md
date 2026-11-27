# Frozen-corpus collision parity supplement

Root confirmed this supplement during performance replay. Run once after all
five timing pairs, with a new dedicated executable; do not rebuild or modify the
frozen timing executables. Use the same requests.txt and model_parameters.yaml.

Each of all14,459 requests independently deserializes and constructs a baseline
PlanningScene from its original full CDR, and acquires the candidate cache entry.
Copy independent RobotStates, set the exact original six-joint seed, refresh
transforms and compare complete-scene collision booleans under the scene ACM.
No IK, target search, pickup-departure ACM override or simulated robot is used.

Pass: exactly14,459 raw/model/scene-identity-verified rows, zero mismatches,
input order and request IDs matching corpus.jsonl. Report clear/colliding sample
counts; an absent outcome class is not_evaluated for corpus coverage, with both
classes already required by independent native fixtures. This is parity at the
archived seed states, not coverage of all possible joint vectors or targets.

Persist every row (input and scene SHA, request ID, old/new collision, cache hit),
stderr summary and /usr/bin/time resource output. Its full-process peak RSS must
remain at most512MiB; this process includes fresh and cached scene allocations.
Preserve partial output and
original pinned inputs on failure; no overwrite/retry. Maximum1800s wall,2GiB
virtual address space,32MiB new evidence. Input/model/argv/binary SHA and source
revision are added to the supplemental manifest before invoking it.
