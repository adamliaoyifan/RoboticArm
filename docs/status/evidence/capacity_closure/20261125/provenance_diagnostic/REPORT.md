# Non-scored floor provenance diagnostic

Owner: Codex engineering, review and test under explicit user authorization. This is not an independent review. Product `fa4842c9` (runtime change `e9fafc5e`), plan `11268d5f`; bundle `5c8c0b996eb2cefaed332b7309e67915eb82288f76db84b34aa3e66a43c3705a` binds 7,484 inputs.

The preceding clock generation remains **coverage1 PASS / original3 FAIL (0/3)** with partial timing evidence. Capacity seeds have not started. No result below replaces that scored failure.

## Qualification and execution

A clean 16-package build passed 424 exact installed test IDs (146 installed modules), 302 installation checks, three native safety tests, three actual observer controls, three installed core controls, and 17 official CLI controls. The first observer provenance control failed because a cached fixture lease predated the preceding clock control. Reading a fresh lease fixed the test; its exact `+1` assertion remains. The failed result is retained. Reuse of unchanged 424 tests and three safety controls across that fixture-only change is explicitly recorded in `engineering/test_reuse.json`.

Fresh rehearsal reached STARTUP_READY in 37.695 s, with complete capture and no residual processes. The same-owner release binds these prerequisites. Exactly one **non-scored** first-box diagnostic, using the original3 profile and unchanged entry survey, completed FULL_CYCLE_PASS:

| Stage | Wall time |
|---|---:|
| Prepare | 95.424877 s |
| Execute | 166.384830 s |
| Return | 26.613725 s |

Run and driver capture, official timing coverage, and 7,484 post-run identity checks all passed. No processes remained. The certification cancellation path was not exercised live; its evidence remains the native controls. Times include diagnostic I/O and do not establish a performance improvement, reliability rate, three-box pass, or capacity result.

## Evidence gained

The actual producer recorded 3,810 integrated receipts (2,546 Livox and 1,264 D555), with 9,789 bottom-layer endpoints across 106 columns. The complete log occupied 5,080,126 bytes of its 512 MiB cap. It binds input points, applied transforms, stamps, observation hashes, receipt/map identity and structure labels. Independent transform reconstruction differed by at most 4.97e-16 m.

Seven exact map/admission replays had zero penetrations. Seventeen entry-survey Livox endpoints at 46–49.7 s fell in previous-case cell (60,21), about 0.337 mm above the configured floor and 1.33 mm above the archived visual floor. That cell did not cause a refusal in this diagnostic. The preceding failed run lacks the relevant middle-of-carry source data, so its six-cell physical cause remains unknown.

## Isolated sensor experiments

All prototype libraries and resources are outside the frozen product install. No occupied cells, map rules, support thresholds, clearances, or product geometry have been changed.

Two native worlds at the captured sensor pose used a flat plane and a real 3 cm box. The correct raw scan ray is 7028, found by direction matching; the observer source index 5650 refers to a compacted masked array. The plane endpoint was 1.348 mm above its actual surface. The box return was 28.704 mm above the floor. Native versus live range differs by 62.65 micrometres, exceeding the frozen 20 micrometre equality gate: exact reproduction is **not established**.

| Candidate | Result |
|---|---|
| V1 plane reconstruction | Rejected: old-view ROI error 488 micrometres; full-field error increases about 0.92 mm. |
| V2 reciprocal-depth reconstruction | Rejected: old-view ROI error 22.91 micrometres and full-field regression. |
| Indexed double-precision publisher | Direction control passed: unmodified rebuild matches stock byte values; index-derived angles have maximum direction error about 5.5e-8 rad. This alone does not qualify a product repair. |
| V2 plus indexed publisher | Rejected: current/old ROI errors 3.63/25.95 micrometres (20 micrometre gate); full-field error increases 0.978/5.856 mm. |

Each native capture binds actual mapped sensor/core/plugin libraries and shader resource paths. No-return and seam controls passed. One raised-box fixture contains no central top-face sample and remains `not_evaluated`; the older fixture has six. A separately frozen aligned fixture is available but has not been executed.

Worst-ray localization shows both small planar inaccuracies and distant finite points that do not lie on the test plane. The second group must not be attributed to interpolation without additional evidence. Two intensity-marker diagnostic worlds retained XYZ exactly. Persistent planar errors used interpolation; distant first-frame-only points used the original nearest branch.

## Subsequent controlled findings

Four three-frame worlds separate startup and steady behavior. Original first frames had extra finite returns (current view 12 false returns dropping to 3; old view 8 dropping to 0). The internal stitching canvas is initially visible in upstream `CreateCanvas()`. A one-line visibility intervention passed eight native controls: first/second/third frame equality at both poses, exact equality with original steady data, and the original failing first-frame negative controls. This is a distinct startup defect, not proof of the earlier scored six-cell cause. Only this narrow renderer change is integrated. A clean focused colcon build passed in 59.95 s with unchanged source hashes; eight additional controls against the actual colcon-installed core/plugin passed with mapped-library identities and zero residuals. This is not a whole-product freeze or live acceptance.

A direct-camera-depth experiment failed the old-view target gate (72.65 micrometres) and was rejected. The next source audit found automatic camera aspect overwrites the configured optical ratio 0.6766132011 with the rounded raster ratio 2048/3027 = 0.6765774694, a 52.81 ppm discrepancy.

Disabling that automatic override in the isolated combined candidate reduces current/old target-plane error to 4.14/1.74 micrometres across all three frames. Actual 3 cm raised surfaces are retained: the prospectively aligned positive has three interior rays with maximum range error 6.19 micrometres, and the old positive has six with 5.15 micrometres. The old edge fixture still has zero central samples; it is not claimed as an interior positive.

**The combined candidate still fails its full-field per-ray regression gate**, with 5–6 regressions per fixture and maximum error increases about 1.60/0.69 mm. Most are at the finite plane edge; an old raised-box edge and one interior numerical residual also remain. The candidate is not integrated. No new false finite or missed expected rays were introduced in these comparisons; that does not erase the accuracy failures or pre-existing raster boundary errors.

The first infinite-plane qualifiers were also overbroad: the SDF contains a finite 20 m plane and 0.1–40 m range. Their out-of-domain distances are not physical truth. New finite-world measurements preserve false-finite and missed-hit counts separately. This correction does not replace old results or relax the 20 micrometre gate.

## Equal-projection interpolation controls

A further prospectively bound 10-world experiment held the compiled renderer, optical projection, indexed publisher and five fixtures fixed. It compared nearest-only sampling with branch-labelled interpolation, preserving three frames per world. All 15 frame-level boundary comparisons passed: fallback XYZ is exactly unchanged, no-return masks are identical, and finite fallback samples are nonempty (9–13 per fixture). This rules out cross-edge smoothing in these controls; it is not a universal claim for arbitrary geometry.

The equal-projection range-regression gate still fails: three rays per current-view fixture and one per old-view fixture, with maximum increases 0.1591 mm and 0.02185 mm. Separate measurements over all interpolated finite-plane returns show maximum surface-normal errors 28.12 and 22.88 micrometres. Target ROI and real-obstacle interior controls still pass. All these measurements and failed gates remain in `analysis/sensor_direction/projection_ab01/`; the precision candidate remains unintegrated.

Next work must distinguish a numerical benchmark from the actual producer/consumer requirement without changing occupancy policy or declaring a failure passed. A bounded actual-observer replay of the native planar and real-obstacle captures can test false bottom-layer occupancy, preserved real hits and unknown semantics across the entire authoritative active hull. Define that control and its scope before running it. It cannot retroactively prove the six-cell historical cause or replace any old failed benchmark.

## Disclosed analysis and setup faults

`analysis/CORRECTIONS.md` preserves the compacted/raw index mistake, standalone upstream CMake alias working-directory error, candidate binaries loading old shader resources, and a qualifier that initially crashed on zero interior samples. Old scripts, outputs and failed runs remain. Interior was explicitly defined as the central 50% of a top face after capture but before candidate obstacle evaluation; the initial plan was not fully sample-complete. No threshold was relaxed.

## Remaining work

Installed canvas qualification is complete. Resolve the remaining steady planar/boundary errors before adopting any combined accuracy repair. Qualify planar precision, discontinuities, no-return behavior, supported scan shapes and a nonempty obstacle positive control. Only an actual qualified product change proceeds through a new build, freeze, rehearsal and scored ladder. Do not clear occupied cells or relax admission to recover a pass. Current-policy capacity and mixed-sequence prefixes remain `not_evaluated`.

## Installed O follow-up 2026-11-26T05:32:37.043635+08:00

Installed-O replay completed: 15 fresh observed-only owners / 45 INTEGRATED frames, exact observed revisions 1/2/3, unchanged input identities. Current planar nearest creates19 false iz0 occupied cells versus candidate0; raised current/aligned backgrounds16→0 while analytic real occupied keys5/19/5 are all retained, including one genuine iz0 old-raised obstacle. No free initialization or map policy change. The finite consumer gate passes for candidate, fails nearest; this is not historical six-cell proof, readiness/admission or product acceptance. Current plane free-key sets differ (ideal48531/candidate48591), preserved in full snapshots.

Nine-texel least-squares diagnostic completed two worlds/three frames; fallback and masks unchanged but same3/1 range-regression rays remain, normal maxima28.11/23.25um. Rejected, no raised extension/product integration. First replay compile missed OctoMap linker arguments (zero integrations); fit qualifier had numpy-bool serialization and archived-copy path errors, all retained. No scored units or capacity started; original3 historicalFAIL unchanged. Next work: measure first-pass camera/raster and exact requested UV to locate remaining precision error before further arithmetic patches. Canvas repair remains the only new product change; clean full freeze/scoring pending. All owned native jobs complete; existing timer retained, no new monitor or external wait.

Evidence: `analysis/sensor_direction/owner_replay02/REPORT.md`, `verdict.json`; `fit_control01/verdict.json`.
