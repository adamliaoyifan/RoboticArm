# Coupled sensor visibility: floor gain is not whole-volume dominance

Generation5 reuses exactly five converged camera/joint intents from generation4.
No new IK refinement, native request, map update, physical action, simulator or
score. Runtime remains04155d5f. Original deadline and resource deviations remain.

## Qualification and domains

Manufacturer source: https://www.livoxtech.com/mid-360s/specs (typical360-degree
horizontal,-7..52-degree vertical FOV,0.1m blind zone). The URL/parameters are
retained in device_spec.json. Nominal FOV/range is not a detection guarantee:
reflectivity, close objects, finite sampling and real clutter remain relevant.
The first preserved before-snapshot measured cloud in livox_frame has5897 finite
points, elevation[-7.0000011,51.9999963] degrees, none outside nominal support at
1e-4-degree Float32 comparison tolerance. This qualifies the coordinate convention
for this prediction, not a physical detection model or device accuracy.

Domain keys/world targets are frozen in domains.json: prior240 sparse-floor
centres,4350 active centres at ix/iy/iz multiples of5, separate453 historical
unknown witness. These are not continuous space, all map cells or packing centres.
Actual URDF FK uses different camera/LiDAR origins and axes. Own meshes move with
each configuration; the same two public furniture priors remain fixed. Omissions
of housing primitives are explicit. Modelled visibility cannot authorize free.

The AABB prefilter is conservative with outward nextafter bounds and closed slabs.
Exact finite triangle masks match the old unfiltered method on all5x13 mesh/pose
pairs,693 camera targets each, plus the named analytic controls, reversed winding
and translated geometry. Numerical broad-phase rounding is not a safety margin.
The command completes in25.995s, child maxRSS469580KiB. Each full4350-point sensor
prediction takes0.069..0.715s, not a live sensor integration or whole-driver budget.

Order deviation retained: the executable qualifies each pose on all693 targets
before its larger-domain analysis, rather than qualifying all five as one phase
first. Every declared pose/control completed; none failed. Do not call strict
plan-order compliance pass. This does not change the final mask-parity evidence.

## Same-denominator results

| Intent | RGB-D floor | LiDAR floor | Union floor /240 | Union volume /4350 | Union witness /453 |
|---|---:|---:|---:|---:|---:|
| baseline |125|99|130|3592|207|
| half, centre |189|157|189|1995|321|
| three-quarter, centre |152|122|152|2584|273|
| half, horizontal plus |202|197|206|2410|453|
| half, horizontal minus |107|32|107|1889|140|

Union is computed pointwise, never by summing sensors. Compared with baseline,
half/horizontal-plus gains76 floor points and loses0. In the volume domain it
gains531 but loses1713 (net-1182); per-height counts and masks are retained.
This is a real tradeoff in the specified prediction, not geometric dominance.
Previously guarded routes for half/centre and half/horizontal-plus remain
finite geometric certificates only. The current generation issues no plans.

## Decision and next information

Do not replace the startup default solely because the floor count improves.
Closer/floor-biased framing increases bottom visibility but loses upper content
that may be needed by the full-arm route. The shared wrist makes camera and
LiDAR objectives coupled. There is no evidence that another sensor automatically
recovers the lost rays. Conversely, single-pose losses do not prove cumulative
map loss: observations at the immutable measured starting configuration may
already cover some regions. That common prior has not been included in this
fixed five-pose domain, and the actual current map remains authoritative.

Next bounded decision should compare existing measured-start observations and
currently unknown planning-relevant volume before choosing a view. It may also
separately test balanced aim angles, but must freeze any new pose/IK allowance.
Startup precedes current-box measurement in this driver; do not smuggle the453
witness or future box dimensions into runtime. Keep original unknown, support,
release and collision margins. A stage-aware policy needs narrow ownership,
explicit runtime cost and final native/motion qualification, not a driver retry
stack. Floor-source metrology, actual view/map gain, prepare, connection, full
cycle, original3 and mixed capacity remain unresolved by this investigation.
