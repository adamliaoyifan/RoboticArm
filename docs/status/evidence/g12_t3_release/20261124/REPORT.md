# G12 T3 dispatch readiness attempt

Decision: proceed with one box conditionally. Reviews disposition accepted the
disclosed third-attempt T1 pass for this finite functional release; both failed
attempts and aggregation deviation stay recorded. Maintenance debts do not
block T3. However the new unscored rehearsal failed before readiness, so no
release file or runnable scored task was issued. Original6904-file freeze and
Claude's T1/T2 pass remain intact.

Exact bundle verify passed. Exact commands.rehearsal ran once: startup child
launch failed SEMANTIC_VENDOR_MISSING for the isolated install's
`luggage_perception/share/luggage_perception/vendor/clip_pkg`. No STARTUP_READY.
The wrapper reports INVALID_ATTEMPT_EVIDENCE because the early launch failure
precedes startup/controller_manager/result.json creation. launch.log contains
the actual first error; the missing controller-manager receipt is a downstream
consequence, not the initial cause. Readiness KeyboardInterrupt is owned cleanup
after launch exit, not an independently diagnosed SciPy failure.

asset_inventory.json confirms CLIP source/install missing in the isolated
worktree, plus YOLO-World checkpoint missing in both isolated source/install.
Both assets exist in the primary source/install. The external semantic receipt
binds Python dependencies, not a clip_pkg artifact tree. CMake installs vendor
contents present at build and treats missing YOLO checkpoint as optional;
check_install currently certifies imports/bytes/lookup, not semantic assets.
This explains how build/install/offline gates passed without qualifying this
launch requirement. No model absence workaround, source-cache fallback or
network download was used. No claim is made about model/backend load until the
actual closure is supplied and qualified.

Attempt wall time7.18s, coordinator7.63s; scored_units0, full sample budget1/1
remaining. Runner called owned teardown exit0, residuals_after=[]; process scan
found no Gazebo/ROS bridge residual. Post frozen verification passed. Evidence
contains exact argv/cwd/exit/times, first launch/readiness logs, manifest and
source archive. Original attempt remains under the bundle's claude_eval/rehearsal.

Next engineering boundary: make semantic vendor/checkpoint explicit, provenance-
bound build/install inputs in a new isolated generation, with healthy and
missing/corrupt-asset behavioural controls at the actual launch consumer. Audit
all semantic required assets together, not CLIP alone. Bind the repaired asset
closure into a new receipt/freeze; do not copy/link files into this frozen
install or repoint frozen launch flags. Missing readiness receipt reporting is
secondary diagnostic debt, not permission to retry this unrelated failure.
Then fresh unscored rehearsal and independent release precede the one live
cycle. Current plan explicitly stops on unrelated startup/capture failures;
no blind retry, product sample, original3 or capacity experiment occurred.
