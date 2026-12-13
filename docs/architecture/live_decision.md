# Measured joint decisions in simulation

The first acceptance case uses one observed carry-on in the current cell.
The simulation profile must select `operation_cpp_decision`, canonical
geometry, LiDAR-only occupancy and event pickup. Hardware has no selector.
The profile switches off trajectory postprocessing to preserve the decision
core's exact timed knots. No planner fallback may mask a refusal.

The unit of work is a PrepareJointOperationV2 request, a retained directed
contact observation, a MapSnapshot and its private scene. Freeze world pose
and model before search. Reject a different frame, hull, owner, revision or
content identity. Request IDs bind route bytes to the selected contact and
observed support. The measured owner evaluates at most eight queries per call.
C++ selects the contact and generates six timed legs. Prepare rebuilds payload
geometry and phase scenes, checks release admission and asks the native
certifier to check the exact knots. The existing latest-map finalizer and
issuance registry retain sole authority. Recheck the source after certification.
Forecasts and preloaded fixture truth never enter the observed map.

## Review units and verification

| PR | Deliverable | Verification and refusal controls |
|---|---|---|
| 01 | Live decision input and route adoption | Installed native core and Python adapter. Change contact, observation, map, transform, route digest and timing. Refuse before issuance. |
| 02 | Simulation selection and full cycle | Build with scripts/production/build.sh, check install, rehearse startup, then run simulation.py with one measured box. Require C++ selection, native certificate, actual attachment and release, fresh top, return and map commit on the same request. |
| 03 | Build and regression repairs | Build with testing enabled and disabled. Repeat historical failing planning and preload tests, including invalid scenes. |
| 04 | World consistency | Compare pinned poses and dimensions at preload, occupancy, preparation, refresh and post-release. Reject invalidated sources and stale candidate reuse. |
| 05 | Survey and removal after PR 02 | Five paired G cases. At least 90% correct top, 75% known volume, no collateral loss or empty steady windows. Check real traversals independently of unknown cells. |
| 06 | Planning after PR 02 | Replay A and B to 10 certificates each, G404 under 5 s preferred and 10 s hard. Compare A08 duration and independent controller samples without changing margins. |
| 07 | Integrated verification | Repeat current-site simulation with the selected revisions. Separate historical replay and measured results. |

## Engineering run capture

Run one headless stack. Use a fresh case directory and inspection of
manifest.json, prepare records, launch log and driver result before teardown.
The initial run is functional and unscored. Bound one case at 32 GiB and
the campaign at 64 GiB. Preserve failed evidence. Measure capture cost
separately before any performance claim.

| Boundary | T1 | Trigger | T2 window and format | Inspection |
|---|---|---|---|---|
| LiDAR and pickup | sensor receipt, revision, observation | missed join or rejected contact | retained request and sensor ring, compressed inputs | inspect survey and pickup records |
| Prepare | request, scene digest and graph transitions | refusal, timeout, stale source | one complete request through terminal response, JSON and CDR | inspect core input, result and certification messages |
| Execute and commit | plan, barriers, release and map identity | controller or verification refusal | one cycle with physics recording and driver log | compare recorded events and resulting map |

A missing join, incomplete replay or failed cleanup blocks acceptance.
