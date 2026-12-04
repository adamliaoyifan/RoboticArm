# S2 recorded route winding diagnostic

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-ROUTE-WINDING-DIAG
- owner: eng/codex/gpt-6
- base_revision: 9f0e64af57d5ce66a3be11eac021dd814b0db2da
- plan_revision: 9f0e64af57d5ce66a3be11eac021dd814b0db2da
- depends_on: none

## Observed case and scope

Full-model O run `o_three_box_06` completed two floor boxes; third stack prepare
returned SEARCH_INCOMPLETE without dispatch. No product source changed during
the run; exact input boundaries and selected RGB-D acquisitions are preserved.
Third prepare accepted10 contacts. First8 local requests returned no place
branch; next returned2 pick/2 place branches. Carry connection cost265.856s;
33 native connection replies timed out.28 failed at opening-inside -> place
entry,5 at opening-outside -> plane. The endpoint validity checks succeeded
for the recorded timeout example, and the recorded last_contact is empty.
Some endpoint J5 values differ by approximately2pi. This is a hypothesis about
search difficulty, not proof of collision, unreachable space or a correction.

Inspect the frozen first failed edge only. Compare original goal against its
J5-minus2pi equivalent, with all other joints/start/scene/constraints/budget
identical. This diagnostic is not a production algorithm and authorizes no
motion. No product modifications, map removal, relaxed collision resolution,
perception tuning or second Gazebo run.

## Exact procedure and environment

Installed production native `snapshot_joint_path_node`, original full robot.urdf
and robot.srdf, ROS_DOMAIN_ID176, localhost only, one persistent ROS caller,
no simulator/controllers/GPU. Native5s request budget unchanged. Run exactly
3 paired repetitions, original then shifted on even pairs, shifted then original
on odd pairs. OMPL stochastic state is not controlled; disclose this and make
no population reliability/performance claim. Wall bound120s, startup readiness
15s; complete each RPC before sending the next. On uncertain RPC stop the
experiment after preserving request; no overlapping native requests.

Before sending, prove SHA256(URDF+SRDF) equals recorded model_sha256; request scene
bytes/hash unchanged; goal shift exactly-2pi in J5; both goals within URDF limits;
every robot link's FK agrees within1e-9m/radian numerical tolerance. The native
request independently checks both endpoint collisions and the complete geometric
connection with original0.01rad sampling. A shifted goal is not the original
bound branch and may not be injected into a live plan on the basis of this test.
Whole local-path rebinding, final trajectory certification and actual execution
would require separate implementation and acceptance.

Command (script is archived beside results before running):

```
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261113/replay_route_winding.py --input docs/status/evidence/loading_tolerance_go/20261113/o_three_box_06 --output docs/status/evidence/loading_tolerance_go/20261113/route_winding_01
```

## Acceptance and aggregation

Diagnostic completeness requires6 terminal typed responses, valid model/FK/
scene invariants, recorded source/binary/parameter/script hashes, all original
and modified exact requests/responses, phase elapsed times, and stopped native
worker/executor. Positive support for the winding hypothesis requires all3
original replies fail and all3 shifted replies succeed with checked geometric
paths. Opposite or mixed evidence is reported as such, never forced to pass;
no original failures means this comparison does not reproduce the live failure.
Missing responses/invariants mean incomplete/not_evaluated. The AND across3
constructed pairs tests this finite mechanism; no production per-unit success
rate is asserted or adopted.

## Dump matrix

| Boundary | T1 | Failure/T2 | Window and cap | Inspection |
|---|---|---|---|---|
| startup/model | source/binary/parameter SHA, PID/readiness | log, original URDF/SRDF, original request and selected-case metadata | one worker,16MiB | manifest/invariants |
| each RPC | ID/variant/time/reason/native checks | exact request, full original scene, response or uncertainty |6 requests/responses,48MiB | CDR and results.json |
| teardown | terminal worker and executor state | exit/escalation/error | one experiment | manifest/teardown |

Total cap64MiB. Preserve every failed attempt in a fresh folder, never overwrite
the original full-model run. No scarce product witness is consumed by this offline
diagnostic, and it cannot replace the missing third box or triggered-view witness.
