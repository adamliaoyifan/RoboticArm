# Actual pre-view map: the floor/upper-space tradeoff remains

Generation6 preserves the original eight-hour deadline. No runtime change, new pose,
refinement, native request, map update, simulator, action or score.

## Replayed input and controls

The actual public ObserverSnapshotPort.capture consumed the exact archived initialization
lease/pages through a no-I/O transport. Every request field matched its archived
counterpart; every input byte matched driver/manifest.json. The healthy capture
completed all11 reads. Independent identity and truncated-page controls refused
with their named production errors; all three released their lease exactly once.
This replays the consumer; it neither reintegrates sensors nor reconstructs old
server state beyond the recorded pages. Evidence provenance has no declared-free.

Source epoch1, map revision5, observed revision342,
last acquisition18216000000ns. Full active volume:
508950 unknown,24741 free,9 occupied.
These pages precede startup CameraInfo/IK/action records by the original monotonic
record order. Geometry/config/epoch match the later diagnostic snapshot, while
map and observed versions remain distinct. Exact key/world-coordinate audit passes.

## Visibility conditioned on this actual input

| Intent | Potentially visible unknown floor /228 | Potentially visible unknown volume /4152 | Unknown volume gained /lost vs baseline |
|---|---:|---:|---:|
|baseline|124|3417|0/0|
|near_half_center|178|1860|391/1948|
|near_three_quarter_center|144|2416|235/1236|
|near_half_horizontal_plus|194|2256|509/1670|
|near_half_horizontal_minus|104|1774|262/1905|

The denominator difference matters:240/4350 are full sparse domains, whereas
228/4152 are their actual pre-view unknown subsets.12 floor and198 volume targets
already free remain retained evidence; a new viewpoint does not erase them.
The453-witness was entirely unknown before the move and is diagnostic only.
A predicted visible unknown remains unknown until actual sensor integration.
No count here certifies free volume, support, a route, prepare or capacity.

## Engineering decision

The partial horizontal-plus intent gains70 currently unknown floor targets but
loses1670 still-unknown volume targets that the baseline model could see. Only
a small fraction was already known, so previous evidence does not eliminate
the coupled-sensor tradeoff. Do not quietly replace the default based solely
on a historical release witness or floor count. A balanced view comparison or
a task-relevant current-box demand is needed to justify the next policy.

The present driver already performs the full pre-view acquisition but discards
the returned snapshot in begin_initialization. That is an available future input,
not a reason to add an unused cache or another map RPC. If a supported selector
is implemented, pass an explicit initialization context to its owner rather than
adding hidden mutable driver state. During BUILDING there is no captured context;
that case needs an explicit bounded default, never invented free space.

Current-box measurement occurs later in this driver, so no startup policy may
pretend to know current/future box dimensions. Any sequencing change must bind
its perception, spawn/real-pickup ownership and new collision scene before tests.
Keep current margins/support/release/unknown semantics. Independent floor-source
metrology and the live prepare/connection/full-cycle/capacity gates remain open.
