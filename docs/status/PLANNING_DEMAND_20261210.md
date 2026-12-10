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
