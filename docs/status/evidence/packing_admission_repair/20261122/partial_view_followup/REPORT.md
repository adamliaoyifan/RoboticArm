# Closer, floor-biased single-view diagnosis

Generation4 follows the original eight-hour goal without renewing its deadline.
It makes no runtime edit, map update, physical action, live or scored run.
The finite result supplies two motion-qualified prediction improvements; it
is not observed map coverage, successful prepare, or packing capacity.

## Evidence-backed result

The same calibrated aperture, actual CameraInfo, immutable measured joint seed,
expanded robot and public planning-scene furniture are used. All four new
intents aim one quarter opening height below its centroid. Their explicit
origin domain was frozen before calculation. Baseline125/240 is reused from
the sealed generation3 bundle; four new refinements each ran once.

| Intent | Predicted visible sparse-floor /240 | Witness /453 | Full-opening corners in image |
|---|---:|---:|---:|
| full-opening baseline |125|199|4|
| half standoff, centred |189|321|2|
| three-quarter standoff, centred |152|273|2|
| half standoff, horizontal plus |202|453|1|
| half standoff, horizontal minus |107|140|1|

The denominator is a sparse active-floor grid, not legal packing centres or
free columns. The453-unknown witness does not rank intents. Occlusion includes
candidate-specific own collision meshes and two public prior boxes. Housing
primitives omitted by the visibility adapter remain explicitly listed and are
included by native collision safety. Unmodelled surroundings may reduce actual
visibility. Losing upper opening framing is an explicit tradeoff for floor
coverage, not a lowered collision margin or permission to mark space free.

The frozen top two intents each passed one current private-scene native full-
arm connection request with the original whole-interior unknown guard:

| Intent | Native result | States checked | Native elapsed |
|---|---|---:|---:|
| half standoff, horizontal plus |CHECKED_GEOMETRIC_CONNECTION|166|0.342s|
| half standoff, centred |CHECKED_GEOMETRIC_CONNECTION|156|0.019s|

These are geometric sampled routes, not historical MoveGroup reproduction,
execution or reliability measurements. Actual endpoint selection and observation
must still pass the existing native IK, MoveGroup guard and measured map gates.
No second native request per candidate, hidden motion retry or extra view occurs.

## Diagnostic failures and qualified control reuse

All five native-script attempts and exact scripts are preserved. Attempts1-3
failed before native process/request creation: wrong prior manifest path, then
two overly strict comparisons of separately serialized scene bytes. Attempt4
started only an owned native service, issued zero requests and stopped it after
mistaking mutable DDS shared-memory mappings for library identity changes.
Attempt5 issued exactly the two frozen requests and stopped its child, exit0.

The scene audit compares every generated ROS message field between the rebuilt
scene and the prior healthy-control request: equal. Re-serialized CDR bytes differ
(170 offsets in the retained comparison). The prior manifest also serialized the
scene independently, so its hash differs from the actual certified request body.
The new requests reuse the exact previous healthy-control scene bytes after field
equality, validating the actual prior request's own scene digest. No historical
file is rewritten or interpreted as matching bytes that it never contained.

The previous mapped-files list contains four volatile /dev/shm/fastrtps_* data
mappings as well as libraries. All remaining stable file identities, including
actual ELF files, match exactly; only the specifically recognized DDS data
mappings are excluded from code identity and retained separately. Native executable,
parameters, robot model and scene semantics match the prior healthy/collision
controls. This classification repair is diagnostic-only and grants no new safety
exception. Prior positive/negative native controls are reused, not rerun.

## Engineering decision and limits

Whole-opening framing is not the only useful intent: in this bounded scene,
a closer floor-biased origin can avoid known foreground projection while
maintaining a guarded route. This supports a separate maintainable runtime
selection change; it does not establish a globally optimal viewpoint, exact
actual coverage or the physical origin of the eight low occupied cells.

A runtime selector must derive targets from current calibrated scene/intrinsics,
rank useful floor visibility against authorized planning priors, retain original
measured-state ownership and explicit compute/IK time allowance, and leave full-
arm motion admission and actual occupancy updates authoritative. It must not read
this453-point historical witness, pre-detection box dimensions, simulator truth
or an unversioned historical joint vector. Avoid shipping the brute-force offline
mesh loop (~4s/cell) as an unbounded driver computation. Record omitted occluders
and fallback/unknown semantics explicitly. Keep the existing single startup action.

Camera and LiDAR are rigidly coupled. A floor-biased optical orientation also changes
the LiDAR field of view; its joint coverage has not yet been compared here. That
second-order effect must be evaluated before making this a default runtime policy.

The independent floor-metrology input, actual observation/prepare/connection,
full cycle, original3 and capacity gates remain open. Old verdicts and original
resource deviations remain unchanged. New observed-free evidence, not this
prediction, must determine whether the map and packing opportunities improve.
