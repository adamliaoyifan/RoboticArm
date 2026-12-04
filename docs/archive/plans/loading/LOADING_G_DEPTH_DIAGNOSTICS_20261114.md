# Preserve G physical-depth coverage diagnostics

Parent LOADING-TOLERANCE-GO-20261113; subtask G-DEPTH-DIAGNOSTICS gen1;
base/plan4b66f98d520960320d906d3c0cfb1302fa2f87ed; depends OBSERVATION-PROGRESS-AUDIT.
Source review and98-recordaudit prove VIEW_EMPTYdrops kernelcounts. Nochange
of perception/fusion/status/time/authorization. Pending retentionpolicy unchanged.

## Implementation

At Store depth mutation boundary attach bounded depth_observation scalar summary
on accepted and VIEW_EMPTYresults. Include kernelrays/hits/free_voxels/admitted/
sampled/rejected, finite/kept counts, revisionbefore/after, modality/frame/latency.
Explicit fields only; no observed_points or perpoint geometry. Pass it through
existing rejected UpdateResult.details and PhysicalDepthIngress status unchanged.
Schema is diagnostic JSON, not new ROSservice or fallback. Other refusalpaths
still have no fabricated kernel outcome. Idempotent replay does not rerun kernel.

## Acceptance

Actual Store/PhysicalDepthIngress with generated PointCloud2: ordinaryhit,
freeonlycrossing,emptyinput,nohullintersection,structureendpointwithoutnativecell,
nonfinite/invalidinput and repeatedreject pluslateracceptedupdate. Verifyexact
reason/status, diagnosticcounts andboundedJSONbytes<2048 for constructedcase;
no pointarray. Refusedcases preserve grid/sensorcoverage/snapshot/lifecycle/query
identity and publish noaccepted snapshot; repeatedVIEW_EMPTY doesnotconsumeid;
lateractualcoverage advances originaltimestamp normally. Existingdepth/grid/
physicalingress tests remain0failure/error/skip. No parameter/tolerance edits.

Freeze test files before first invocation: test_grid_depth_transaction.py,
test_cargo_physical_ingress.py,test_physical_grid_rays.py plus new
 test_depth_observation_diagnostics.py. Source/installed eachfullmatrix AND of
constructedcases,minimum1pernamedfault, no statisticalreliability claim.
Qualifiedbuild86 andsource/installbyteparity. Exactownedcommit/nearestarchitecture
and role note, evidence .../20261114/g_depth_diagnostics/. Allfailedcasefixtures/
logs/CDRs plus expected/actualstateunder evidence, freshattempts,256MiBtotal.
Command production/run.sh /usr/bin/python3 <evidence>/run_tests.py source source01;
production/build.sh --evidence .../build86; installed installed01; qualify.py.
NoGazebo/noROSnode. NoactualGclosureclaim fromcomponent; nextactualrunrequires
pendingcrossboxpolicy decision andfullcapture. OriginalG04remainincomplete.
