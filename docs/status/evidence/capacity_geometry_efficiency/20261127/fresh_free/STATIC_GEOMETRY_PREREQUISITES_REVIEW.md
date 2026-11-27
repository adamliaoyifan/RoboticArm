# O1 static cargo geometry prerequisites: independent source review

Review scope: read-only inspection of the current producers, consumers and
named retained reports. No new data sweep, raw-cloud processing, native run,
Gazebo, product edit or change to the frozen offline audit. The accompanying
`static_geometry_prerequisites_manifest.json` binds the inspected small files.

## Decision

There is useful source-bound measurement evidence already available; O1 is
not blocked by an absence of all calibration or all measured dimensions.
However, none of the inspected sources supplies the complete qualification
needed to reduce the released object's world collision bound. Keep automatic
replacement `not_evaluated` and retain the existing object. This is not a
claim that hardware remeasurement is a prerequisite for every offline step.

The plan's O1 requires qualified post-observation static geometry, exact own
object replacement after retreat, immutable retained snapshots and agreement
with the next preparation scene. A top-coverage check, an initially configured
allowance, or a small fitting residual establishes only part of that contract.

## Existing sources and actual consumers

| Source | Direct fact and current use | Limit for O1 |
|---|---|---|
| `attachment_geometry.yaml`; `payload_geometry/attachment_geometry.py` and `payload_envelope.py` | Measured W/D/H and tool-to-box pose are frozen once with 10% dimension growth, 5-degree tool-normal yaw and 5 mm away-contact allowance. The conservative envelope feeds spatial admission and full motion. | Configuration expressly says diagnostic bounds with no statistical coverage claim. It does not separate calibrated measurement error from transport or settling error, and does not authorize discarding any component after release. |
| `dynamic_top_surface.py` | Fits connected observed top-plane points, trims plane residuals, encloses their convex hull with a minimum-area rectangle and applies configured extent compensation. Confidence combines support, inlier fraction, residual and area; yaw validity uses aspect ratio. | These are observations and fit-quality gates, not absolute pose/dimension error intervals. The observed top/lid need not enclose the body's sides, wheels or occluded extremities. |
| `platform_free_pipeline.py`; `top_support_estimator.py` | FULL_3D requires fresh measured support from the same acquisition and settled preprocessing. Height is measured top minus measured support. Support residual is the median inlier deviation; confidence combines side coverage and point count. | A median residual is not a maximum error or calibrated coverage interval. Pickup support inference is not post-release multi-object identification or a complete ULD body model. |
| `geometry_window.py`; detector call at `luggage_detector_node.py:1725` | A bounded same-instance window retains observed lateral extents and bottom, reports dimension spread and current top, and explicitly labels `accuracy_scope=repeatability_only`. | `stationary=True` is the default and the detector does not supply an independently measured stationary flag. Repeated biased/occluded observations can remain stable. The window does not prove absolute accuracy or current released-own-object identity. |
| `DetectedLuggage.msg` | Carries measured dimensions, pose, acquisition stamp, top/support validity and confidence, plus height-source provenance. | It has no bounded pose/dimension errors, calibration identity, released-object association or stationarity receipt. The detector emits `id=detected_box`; its internal instance/generation is not a released planning-object identifier. |
| `runtime_ports.py:369–445` | `finalize_world` verifies the owned pickup object and renames its retained geometry to `joint-operation-placed:<plan_digest>`. Release adoption checks measured top coverage and records fresh-free evidence. | Coverage is expressly not identity proof. The retained pose follows the settled plan transform; adoption does not fit a newly qualified complete static box or replace its dimensions. |
| `released_geometry_evidence.py`; `fresh_free/REVIEW.md` | A complete acquisition receipt interval can qualify the temporal origin of newly sensor-free transitions. The recorder emits `static_geometry_qualified=false` and `retain_existing_bound`. | Temporal qualification supplies no range/extrinsic/body-coverage bound. Existing O ray-miss semantics export whole free voxels without proving every point inside each voxel empty. |

## Materials that can be reused offline

These are existing inputs, not new experiment requests and not permission to
feed truth or catalog geometry into an online producer.

1. **Accepted sensor transforms and measured alignment residuals exist.**
   `docs/architecture/eef_sensor_frames.md` identifies the locked CC600
   ChArUco optical transform and the accepted Livox/D555 alignment.
   `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml` binds the
   bag and transform, and records XY RMSE after fitting: all points
   0.5105 mm, corners 0.6467 mm, edges 2.4382 mm. These are measured table-patch
   registration residuals, not an upper bound on absolute box geometry at all
   ranges/poses. The old CAD-origin prerequisite was explicitly retired; it
   must not be resurrected as an O1 blocker.
2. **Finite simulation sensor precision qualification exists.**
   `capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/consumer_scope01/`
   retains its prospective plan, exact analytic worlds, acquisition outputs,
   freeze identities and verdict. Four perturbed views have 335–626 floor
   rays each and maximum plane-normal errors 2.969–5.235 micrometres; the
   installed O consumer reports zero false occupied floor cells. Installed
   parity in `provenance_diagnostic/engineering/precision_install/native/`
   covers five fixtures and three frames each. This qualifies the named GPU
   LiDAR fixtures and numerical mechanism. The original review explicitly
   retains global numerical failures and excludes general renderer/hardware
   accuracy. It is not RGBD body-bound qualification or a whole-voxel empty
   certificate, and reuse must match the actual source/library/configuration.
3. **Measured support replay inputs exist.**
   `placement_prior/g1/support_capture01/support_geometry/case-00/inputs.npz`
   is retained (464,308 bytes). Its recorded analysis isolated the old
   platform 0.66 m versus declared 0.86 m mismatch; later exact failed fits
   are retained under `support_failure_capture01`. These are useful support
   inference witnesses, not current released-body coverage. Do not borrow an
   old fixture's dimensions or frame error as a current bound.
4. **A body-containment counterexample is already quantified.**
   `geometry_plan_reuse/20261113/simulation_01/payload_containment_eval_v5.json`
   is retained. Its review reports sampled envelope excess of 6.630/6.143 mm
   for boxes 2/3, actual collision dimensions 550 x 400 x 250 mm, and detected
   width/depth underestimates of 47.339–54.451 / 30.232–40.699 mm. The separately
   measured lid reference differs from the body. This is finite simulation
   score/reference evidence, not a physical hardware bound or a current-product
   regression verdict. The original review records missing synchronized raw
   perception windows, so this archive alone cannot attribute the error to
   segmentation, fit, pose or history.
5. **Current temporal and ownership prerequisites already have focused controls.**
   `fresh_free/REVIEW.md` and `uncertainty_audit.json` preserve the delayed-sensor
   counterexample, receipt-window conditions and existing uncertainty owners.
   These can be reused without another live campaign. Their positive result
   covers freshness, not a positive spatial geometry replacement.

## Still missing for a smaller complete static box

| Required premise | What remains unestablished | Minimum action using existing boundaries |
|---|---|---|
| Source-bound spatial error | Range/incidence/depth alignment, acquisition-time transform and motion errors propagated into the named world/container frame for the observation actually used. | Reuse the accepted transform, exact source configuration and existing finite precision reports only within their proven domains. Produce an explicit bounded-domain qualification or mark unavailable; RMSE, fit residual and configuration allowance cannot stand in for it. Hardware-only residual gaps require physical reference measurements only if hardware qualification is claimed. |
| Complete body and occlusion coverage | Which side faces, lower body, handles/wheels and occluded regions are bounded; which original uncertainty components remain. Top support and nominal top coverage do not supply this. | Associate available measured views with the exact own object and retain the old bound wherever those views cannot constrain the body. Existing support/top archives support limited diagnostics; the recorded missing raw windows cannot be reconstructed from fitted dimensions. |
| Whole-cell negative-free authority | That the proposed removed volume is empty, including space between rays and inside each 2 cm voxel; thin objects, boundaries and occlusion remain possible. | Define a conservative free subset from bounded observation support before subtracting it. A fresh FREE label alone is insufficient, and a planning collision margin is not a substitute. Existing maps remain valid under their existing planning policy; this extra inference concerns deleting a separate bound. |
| Settled identity and stationarity | Post-release pose/model belongs to `joint-operation-placed:<plan_digest>` and stayed stationary during the qualified window; a planned pose or tracker default is not that observation. | Bind the observed instance and acquisition interval to the retained own ID and verify the current scene before any update. Preserve the old object on ambiguous, stale, unconfirmed or moved evidence. |
| Conservative replacement and transaction | Every old-bound part not excluded by qualified free evidence survives; unrelated objects/OCC/unknown/ACM and retained snapshots are unchanged, next preparation sees the new identity. | A focused pure-geometry enclosure check and an exact-own-ID scene transaction can be tested offline without choosing new physical error constants. This is implementable prerequisite work, not proof that real observations qualify or permission to enable shrinking. |

World/base/container transforms must use the active scene; container coordinates
are absolute with floor 0.53 m, while dimensions remain sizes. In particular,
an error interval must state its frame and phase before being propagated.

The immediate action is to keep the present runtime behavior and preserve these
specific reusable sources and missing predicates. No new parameter guess,
general calibration campaign or live retry follows from this review. Completing
the remaining pure geometry/transaction controls is possible offline; completing
O1 itself still requires a positive source-qualified complete-body observation.
