# Renderer last-ray repair: bounded engineering stage

## Cause and scope

Native static controls reproduce the archived wrong endpoints with no robot,
TF transport, payload, or map. All78 associated archived endpoints correspond
to horizontal column359. At the first archived pose, four matched control
ranges differ by38–53 micrometres. In the control, all32 last-column ranges
match column358 within0.184 micrometres despite different published directions.
This is a simulator sensor-generation defect, not authorization to erase hits.

Installed package is libignition-rendering6-ogre1 6.6.4-1~jammy. Upstream tag
ignition-rendering6_6.6.4 resolves to9ee7e969f885dc75267404a01f1911bc511c94f1.
Pinned OgreGpuRays.cc SHA256 is
58a0aa97c2975350f9aa54c0c8ef45befc9370fdb39ea4f915d92a191415cfc4.
Its CreateMesh clamps an out-of-range last texture index by decrementing both
the texture index and the horizontal sampling angle. The latter chooses the
preceding ray's range. Native measurements and source agree on this mechanism.
Source: https://github.com/gazebosim/gz-rendering/blob/9ee7e969f885dc75267404a01f1911bc511c94f1/ogre/src/OgreGpuRays.cc

## Proposed patch and boundaries

rendering-last-ray.patch clamps only the texture index. Sampling angle stays
unchanged. No FOV/density changes, unknown/free changes, floor offsets, occupancy
removal, last-column deletion, calibrated height band or product tolerance edits.
Changing scan endpoints alone is not a reliable fix: the same endpoint branch
can occur for other FOVs. No LD_PRELOAD interposition or hand-edit of system libs.

Build the exact patched dependency in an isolated prefix; before native controls,
record libraries actually mapped by Gazebo. Retain source identity/patch/build
commands and logs. Package integration must make this dependency reproducible
through the production build and install identity check; a cached development
library is not an accepted product dependency. Prefer one narrow vendor owner,
not correction logic added to perception, mapping or placement.

## Verification before any new score

1. Pure boundary controls cover first ray, interior texture boundary and final
ray for one/three textures; assert requested angle is preserved and texture
index valid. These do not substitute for native rendering.
2. New non-scored generation compares original and patched libraries on identical
frozen plane/raised fixtures, at most3 launches,90s capture each,300s total,
128MiB retained. Preserve baseline; no overwrite of the completed two controls.
3. Require one complete cloud per fixture and recorded loaded-library hashes.
Missing capture => not_evaluated. Single samples measure deterministic geometry,
not reliability. Check the last-ray first-hit residual and first/last duplicated
360-degree ray agreement; no other ray may change beyond float arithmetic noise.
4. Raised-object rays must remain occupied endpoints; the repair must preserve
measured obstacle geometry rather than filtering a low-height band. Report full
range/height errors and any residual renderer error, not just a passing label.
5. Only after native evidence qualifies the repair: focused package/build tests,
new freeze, startup rehearsal, single complete cycle, original3, then existing
capacity ladder. Historical Q7 remains FAIL and its two attempted boxes remain
charged. No scored retry under its old contract.

## Acquisition issues preserved

Initial full git clone failed with GnuTLS recv error. Codeload transfer timed out
at60s with a partial archive (not a qualified source). Filtered checkout fetched
commit metadata successfully; source materialization/build status must be read
from subsequent logs. No package source or installed binary is yet changed.

### Native g2 decision thresholds (before patched native samples)

Use identical saved world.sdf fixtures. Plane: for duplicated full360-degree
first/last rays with an analytic floor intersection away from the finite plane
edge, maximum first/last range disagreement <=0.002m; last-ray height error in
the archived nominal-box ROI <=0.001m. These are numerical fixture accuracy
gates, not changes to any production clearance or floor threshold. The old
10.9–13.6mm range error and8mm false height cannot pass these controls.

Other columns: finite/invalid classification must agree and maximum range change
<=0.00002m between original/patched captures on each identical fixture. Raised
control: every previously finite non-last ray whose analytic first hit is the
30mm box must remain finite with the same unchanged-range bound; last-column
rays must use the appropriate analytic first surface. Preserve and report all
violations; do not relax these thresholds after viewing a failed result. A
failure requires explanation/new hypothesis and a new control generation.

## Native g2 invalid treatment and g3 continuation

g2 preserved: all three captures exit 0, but both intended patch cases mapped the system library; loaded-identity gates and geometry gates failed. No patch efficacy conclusion. First install log contains an installation error (missing unversioned plugin alias), contrary to the earlier progress statement. Upstream configure creates this alias relative to its working directory; configure04 was run from the build directory and install02 returned 0. Removed only our dangling configure-created link from the repository root. Source patch and library bytes unchanged.

g3 repeats the two plane arms and one raised patch control, once each, after installation correction; identical g2 geometry thresholds, 90s per capture / 300s total / 128MiB. Native runner now requires actual mapped renderer SHA to equal the expected arm at capture. No scored units. Freeze binds runner, judge, patch library and exact unchanged worlds before invocation. Historical g2 result remains failed identity/not evaluated patch.

## g3 loader precedence and g4 continuation

g3 patch plane captured system library despite complete installation; identity gate refused and raised case was not invoked. Offline resolve_rendering_path.cc through installed SystemPaths shows default installed directory precedes lazy environment paths. Therefore plugin environment alone cannot select this fork. g4 uses the paired upstream core+Ogre libraries from the same pinned source, prepending the isolated library directory to LD_LIBRARY_PATH so the core default plugin directory points to its own install. No system files edited. Reuse exact g3 baseline; once each patched plane/raised, same numerical criteria,90s each/300s/128MiB,zero scored units. Bind core and plugin bytes and retain actual maps. Earlier g3 analysis attempt failed on absent raised input, no verdict.

## g4 genuine patch failure; g5 corrected endpoint UV

g4 mapped the patch and preserved all6901 other finite rays exactly, but every last-column range became1m. UV calculation with actual camera partition (3*(FOV/3)) produces u=-5.55e-16; shader explicitly returns vec4(1,1,1,1) for out-of-range UV. First patch is rejected. v2 also clamps horizontal UV to its mathematically valid [0,1] domain, with no angular delta change and no vertical/FOV/obstacle policy change. Preserve v1 libraries/install. g5 once each plane and raised, reuse g3 baseline, identical thresholds/budgets to g4. Build and install02 exit0; premature install01 failed while compilation was pending and is preserved as an orchestration error.

## g5 upper-right corner failure; g6 complete UV boundary

g5 passed target-floor max0.289mm and raised-range max0.344mm, all6901 other finite rays unchanged. However seam gate failed in ring31 only: upper-right corner v=-4.44e-16 also reached the1m shader sentinel. Preserve failed verdict. v3 bounds both UV coordinates, justified by camera enclosure of all requested rays, without changing requested angles or shader obstacle semantics. g6 uses identical tests/thresholds/budgets once each plane/raised and exact g3 baseline; core+plugin identity frozen before invocation.

## g6 qualified; g7 colcon-installed integration control

g6 all9 gates passed (first/last max0.746mm, target floor0.289mm, raised0.344mm;6901 unaffected finite rays exactly unchanged in each fixture). Local offline vendor archive/patch package builds and installs successfully through colcon. g7 repeats plane/raised once each with the actual colcon environment hooks, no manual renderer override. Same geometry gates plus paired-core hash check. Bound native control≤300s/128MiB,zero scored boxes. This validates install selection, not full packing. Two scoped runner test collection setup errors were preserved (launch plugin collection, missing test-fixture path); corrected harness follows existing installed-test fixture setup without changing tests.
