# Archived unissued route certification controls

Product/native prefix eb1ba6e2. No Gazebo, scoring, map writes, controller or
physical attachment. One isolated validator process, <=3 RPC,5s request budget
and15s transport watchdog each; process startup<=20s and cleanup<=5s.

Before calls require reconstruct_chain.py exact six-leg knots counts/durations,
original-scene guide check, measured frozen geometry digest, model identity,
all endpoints/aperture FK, three phase payload consistency. The retreat scene
is generated from the request's original full carrying scene and the actual
settled nominal pose; never use the guide's omitted-occupancy scene.

1. Positive: preceding successful original3 box2 archived certification request,
   same scenes/legs/policies, diagnostic request ID and5s budget only changed.
2. Unissued box3: reconstructed exact paths/timing; all samples/legs checked
   by installed native validator. Require result0/all_valid and full leg results.
3. Negative: same box3 request plus a0.2m cube at a carry endpoint tool pose,
   only in carrying scene. Require collision refusal, not timeout or malformed
   request. Keep all other dimensions, sampling, margins and policy fields.

Archive raw request/response CDR, source hashes, original/diff fields, elapsed,
per-leg results, node log, process exit and model SHA. Any failure retains its
actual verdict; no retries or budget changes. Passing establishes a finite
native whole-chain witness, not an issued plan, ownership admission or live
success. Historical original3 remains FAIL2/3.
