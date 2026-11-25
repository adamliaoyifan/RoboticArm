# Installed O consumer replay

## Scope and identity

Non-scored offline diagnosis, Codex engineering/review/test under the user's
same-owner authorization. This is not independent review. No product bytes,
unknown policy, safety margin, support threshold or occupied cell were edited.
The native renderer captures were already archived; this replay did not start
Gazebo. `input_identity.json` binds the installed fa4842c9 O headers/libraries,
actual first-box geometry/configuration and executable source. `build/ldd.txt`
confirms the two O dynamic libraries resolve to the frozen isolated install.
Per-case identities bind each distinct scene and frame, not one shared scene.

15 fresh owners consumed 45 frames. Each owner began observed-only; no
InitializeEmpty, verified-free record or synthetic extra observation was used.
Actual `ObservationStore::integrate`, `Snapshot::cell` and `surface` behavior
produced the results. All observations are INTEGRATED, revisions 1/2/3 exactly.
Analytic controls are explicitly synthetic finite plane/box intersections.

## Results

The following are occupied active cells after the third frame. All three
frames show the same occupied-key comparisons. Free/unknown state and every
known cell/log-odds value are retained in per-frame snapshots.

| Fixture | Analytic | Nearest | Interpolated | Candidate missing analytic occupied keys |
|---|---:|---:|---:|---:|
| Current plane | 0 | 19 | 0 | 0 |
| Current raised | 5 | 21 | 5 | 0 |
| Old plane | 0 | 0 | 0 | 0 |
| Old raised | 19 | 19 | 19 | 0 |
| Aligned raised | 5 | 21 | 5 | 0 |

Current-plane nearest returns create 19 false bottom-layer occupied cells.
The raised current/aligned fixtures create 16 extra bottom-layer cells. The
candidate removes these false hits in these finite controls and preserves
every analytic obstacle key. Old-raised retains a genuine bottom-layer
obstacle key: the result was not achieved by suppressing all iz=0 occupancy.
The current-raised fixture has no central-top interior ray, but does have five
active obstacle hits; do not equate these two sample definitions.

All owner receipts and analytic controls pass. The candidate's **finite
consumer controls** pass; nearest fails the plane false-occupancy control.
This confirms a renderer-to-map mechanism in these controlled scenes, not the
unique source of the historical six-cell scored failure. Candidate and ideal
free-key sets are not claimed equal (current plane 48,591 versus 48,531 free
cells); full maps and differences remain available.

## Limits and engineering decision

The scene contains the declared floor and optional real raised obstacle. It
does not reproduce the complete ULD, robot/self-mask, observation sequence,
static structure labels or an admission request. Readiness, placement/full-arm
admission, original3 and capacity are **not_evaluated**. Configured O floor is
0.53 m, while this archived visual floor is about 0.529006 m. The result does
not establish robustness when true geometry lies exactly on a voxel boundary.

The previous numerical gates remain failed. A subsequent nine-texel
least-squares intervention (`../fit_control01`) changed the planar estimator
while holding scene, projection and publisher fixed. Two worlds / three
frames each retained no-return and fallback parity, but still failed with the
same 3 current / 1 old regression rays. Maximum normal errors are 28.11 / 23.25
micrometres; maximum range-error increases 0.15981 / 0.02185 mm. No raised
extension was run, as the prospective plane gate failed. This disfavours
simple stencil averaging as the cure; it does not locate the remaining error.

Do not adopt the precision patch or rerun scoring on these results alone.
Next diagnosis should measure the first-pass camera/raster and requested UV
against their own exact transforms before another arithmetic intervention.
Retain the already qualified canvas startup fix independently. No per-case
ray exclusion, floor filter or threshold relaxation is authorized by this report.

## Reproduction and disclosed execution faults

From the workspace, run `python3 <sensor_direction>/run_owner_replay.py
--output <fresh-directory-containing-PLAN.md>` then point the saved qualifier
at that output. The original commands, binary inputs, source hashes, native
snapshot outputs and 15 result files are retained. Output about 135 MiB is
below the 1 GiB budget; integrations each fit the 120-second bound.

First compile attempt lacked explicit OctoMap linker arguments and failed
before any owner ran. `owner_replay01` preserves that command/error/source;
attempt02 adds the missing libraries and uses a fresh directory. No result
was overwritten. Fit qualification initially failed JSON encoding of a NumPy
boolean; the source and error are preserved, then converted with `bool()`
without changing predicates. An erroneous invocation of the archived copy
from its different directory is also preserved as `qualifier_bad_location.log`.
No additional native worlds were launched for either qualifier error.
