# S2 recorded alternate-branch diagnostic

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-ROUTE-BRANCH-DIAG
- owner: eng/codex/gpt-6
- base_revision: 9f0e64af57d5ce66a3be11eac021dd814b0db2da
- plan_revision: 9f0e64af57d5ce66a3be11eac021dd814b0db2da
- depends_on: S2-ROUTE-WINDING-DIAG

## Evidence and competing explanation

The simple equivalent J5 shift failed the prior paired diagnostic. Do not change
production on that basis. The recorded valid ninth local response also contains
a second place branch: different elbow and several finite joint windings. The
next finite diagnostic tests that actual already-returned branch, with original
scene/inside-opening start. It does not generate a perfect new pick or place pose.

Use the ninth local response's place branch index1, including its complete
incoming/outgoing rows. Compare raw entry against a uniform full-turn shift of
that SAME local branch. For each revolute joint enumerate integer2pi offsets
that keep EVERY incoming/outgoing row within its actual URDF limits; choose
the permitted offset minimizing raw entry distance to the recorded inside
start. Never change the inside start, link geometry, map, support, payload,
path constraints or placement. All-link FK of every local row before/after
must agree within1e-9 numerical matrix error. Original branch0 versus branch1
TCP agreement must satisfy existing endpoint1e-4m/1e-3rad tolerances. These are
numerical model checks, not observed hardware accuracy.

## Procedure, workload and artifacts

Exactly3 paired raw-branch/shifted-branch RPC repetitions at original5s budget,
alternating pair order. Exact installed native connector/model, ROS_DOMAIN_ID176,
localhost, persistent caller, no simulator/controller/motion. Native endpoint and
complete geometric checks remain0.01rad. Startup15s, total120s wall bound; no
overlapping or uncertain RPC retries. OMPL seed uncontrolled: disclose finite
sample scope. Source and binary are frozen throughout.64MiB cap per attempt.

```
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261113/replay_route_winding.py --input docs/status/evidence/loading_tolerance_go/20261113/o_three_box_06 --output docs/status/evidence/loading_tolerance_go/20261113/route_branch_01 --local-branch-index 1
```

Extend only the ignored diagnostic script before launch; preserve its original
copy in route_winding_01 and archive this version in the new run. Retain exact
original request, local response, both derived requests/responses, all joint
offsets/FK errors/model/scene/binary/script/parameters, elapsed/check counts,
startup and clean worker/native teardown. Same dump tiers/caps as the original
winding diagnostic: model/startup16MiB plus6 RPC captures48MiB. Do not rewrite
any previous scored or diagnostic artifact.

## Acceptance and conclusion

Complete diagnostic requires6 terminal bound responses, every invariant above,
hash-valid artifacts and clean teardown. Positive support for a compatible
equivalent branch requires raw3/3 failures and shifted3/3 checked successes.
Both failing, mixed or raw succeeding is reported without forced success or
production adoption. Missing response or invariant means incomplete. AND over
the3 finite pairs is a mechanism comparison, not a required production success
rate. An edge success is not a full local-path native certificate, retimed
whole plan, three-box success or hardware qualification. Any product adoption
requires an independently dispatched, complete branch-binding change plus
focused native/full-chain regressions; no runtime joint-angle wrapping.
