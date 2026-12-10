# Demand-driven preparation implementation

- base_revision: 26cd9d246256b6bde52201ecbc4886694c0534d6
- plan_revision: be1fd094
- worktree: /tmp/elfin-planning-demand
- production_default_changed: false

## Identity stage

Opt-in search_identity_reuse gives snapshots and actual local checker scenes semantic digests. Collision-object subtrees are byte-compared; mutable messages are not memoized by object identity. Phase query identity and witness keys share the actual payload-stripped scene digest. All checker message fields and native validation remain unchanged. New keys use explicit v2 namespaces and remain request-local.

Installed behavioral controls: identity/CDR roundtrip, map/scene/surface/obstacle invalidation, mutable message changes, both phase query field parity, shared calls and original session rules. Test bootstrap failures (missing fixture path, auto-loaded launch plugin importing unrelated tests) preserved; isolated test copies with plugin autoload disabled resolve wiring only. No timed replay or speed claim yet.

## Remaining

Demand group ownership, contact sharing, unchanged-resource checks and paired timing gates remain in progress. No simulation or production promotion.

## Candidate and resource stage

`candidate_expansion=demand` distributes exact family rows through one resumable producer, instead of replaying the same frontier groups for every binding consumer. Keys include geometry, contact receipt, region and compact support/orientation inputs. Original per-position opportunity remains. Completed families suppress duplicates only; interrupted producers and capacity overflow retain fallback coverage. Region producers use their already-ranked member order. No speculative infeasibility or unproved region pruning was added.

`contact_quality_reuse` is independent and only reuses complete receipts on an explicitly retained immutable observation. Model, detection, sample/policy/retention identity, exact numeric queries and refinement settings participate; live-service results and incomplete responses are not reused. Hits retain original query IDs and log consumer aliases. Grasp-independent priority scoring and contact geometry reuse already present in the baseline are preserved.

EventMemory skips rebuilding an unchanged wholly tracked graph. Untracked mutable graphs still poll; no blind periodic resource-check interval is introduced. The new experiment YAML sets 2GiB and opt-in flags; production defaults stay reference/1GiB. Installed focused controls:39 identity/session +27 candidate/contact/memory controls passed. Resource fast-path benefit is not yet measured.
