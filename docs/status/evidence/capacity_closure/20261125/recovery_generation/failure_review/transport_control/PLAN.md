# Native transport client lifetime control

Base product 0015e996; non-scored, no Gazebo or product mutation. Installed ignition-transport11 11.4.2 and msgs8. Server uses SerializedStepMap over an empty request, matching the failed service signature; response is a synthetic empty state (transport qualification only).

One isolated partition, one server, at most 1000 fresh client processes, each nine 1000ms reads with 100ms spacing until first response, maximum 600 wall seconds. Stop fresh series on first exhausted client; preserve all server/client verbose logs. Then 1000 requests on one persistent client, within same outer 600s bound. Each process command and result is retained. Compare received/result/state flags, elapsed time and server callback counts. A no-failure result does not prove the historical cause or reliability. A reproduction must be traced to receiver endpoint/identity, not merely matching timeout text. No scored launch or hidden mutation retry.

## Endpoint reuse follow-up

Attempt01 reproduced nine server response routing failures at fresh client364, while one subsequent persistent client completed1000 calls. Next bounded control (not a product fix): instrument the public NodeShared response address/UUID. Use a test-only LD_PRELOAD wrapper that binds the client's response socket (second TCP bind) to one reserved localhost port, forcing endpoint reuse across processes; server remains unmodified. Maximum four clients, nine reads each,45s. Compare with persistent client sharing the same endpoint. This isolates address reuse from traffic and map construction. Save wrapper/source/commands; do not apply preload to production.
