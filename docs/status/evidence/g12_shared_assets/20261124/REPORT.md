# G12 shared installation asset repair

## Result

Engineering repair passed. Four previously absent install links now reference
the authorized shared CLIP vendor and YOLO-World checkpoint;137 regular asset
files have exact content/size records. Existing6904 protected source/install/
offline-input bytes remain unchanged. New deployment freeze protects6931 files,
with additional strict link topology and full asset-tree checks. No product
source edit, rebuild, policy change or scored invocation occurred.

Actual installed consumer constructed offline successfully. Installed-runtime
checks passed291/291. Real CLI gate qualification passed18 controls in its
initial version and22 in its final version; these are synthetic admission
controls, not product samples. Both versions' commands/outputs are retained.

Fresh engineering rehearsal passed STARTUP_READY: coordinator31.924s,
one attempt31.476s, scored_units0, capture_complete=true, missing=[],
residuals_after=[]. Expected installed gz_ros2_control/gz_hardware_plugins
libraries and joint_command_capture were actually mapped; runtime errors=[].
Rehearsal exercises startup/readiness only. Its non-start driver default
map-initialization argument does not certify observed-only packing; all scored
cases explicitly require observed-only. Historical failed rehearsal stays in
g12_t3_release and old g2 evidence; it is not reclassified.

Dispatcher release validation passed through identity_gate's actual live
check-only CLI. New case_gate correctly refused actual product entry with
ENTRY_REHEARSAL_MISSING: Claude must first run the prospectively authorized
frozen unscored entry rehearsal into its own output directory. No live product
was launched by this control. Synthetic controls separately exercised healthy
entry and identity/scored-work failures.

## Deployment and reuse

Deployment executable: shared_assets.py. Receipt: asset_receipt.json. Actual
consumer: consumer_probe.py/log;291 check output: install.json. The link
destinations are all under the primary workspace src/luggage_perception;
package imports and native libraries still resolve only from the tested
isolated install. Ignored model assets are explicitly external dependencies,
never represented as git-tracked product source.

reuse_identity.json binds unchanged old protected bytes and exact independently
produced T1/T2 report hashes. No offline success is invented for the added
assets: their actual consumer and gate proofs are new and separately named.
No regression retry or build was necessary for installation-only links.

## Campaign

PLAN.md / CLAUDE_EXECUTION.md and frozen bundle define single carryon,
original3, historical mixed seed0/1/2 first10 each, then optional seed0 first30.
Single and original3 require full product AND capture pass. Safely bounded
mixed search stops are terminal results for their sequences and may continue
to a distinct seed; execution/capture/identity failures stop the campaign.
Capacity30 requires seed0 ten-box completion and full predecessor audit/owner
qualification. Maximum6 invocations /64 boxes, zero scored retry. Actual
capacity, product cycle and P1 live results remain not_evaluated here.

## Recurrence prevention and evidence limits

Failure family: clean tracked-source build omits ignored semantic data while
import/byte parity passes. Prevention: deployment receipt + actual installed
offline semantic construction + STARTUP_READY before scoring; gate checks
missing/mutated/retargeted assets through real CLI. Existing import checks
remain correctly scoped and are not misreported as model qualification.

Raw154MB sensor bag and41MB runtime source archive remain durably local under
engineering_rehearsal/attempt01, with manifest SHA256; avoid duplicating these
large payloads in Git. Smaller receipts/CDR/config/logs and all gates/plans are
committed. Shared external weights stay at authorized linked paths with their
own per-file hashes. No evidence claims a measured physical capacity, improved
success rate, P1 useful gain or real P2/P3 deployment authority.

## Pointers

- `PLAN.md`, `CLAUDE_EXECUTION.md`, `FREEZE.json`, `dispatch_bundle.json`
- `asset_receipt.json`, `reuse_identity.json`, `reviews_live_release.json`
- `engineering_rehearsal/summary.json`, `engineering_rehearsal/attempt01/manifest.json`
- `gate_controls02/summary.json`, `old_identity_before.log`, `old_identity_after.log`
