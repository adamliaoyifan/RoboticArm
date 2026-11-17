# Helper and wire retirement evidence

Read `summary.json`, `frame_inventory_delta.json`, then the corresponding
command JSON/log/JUnit only as needed. Review report:
`docs/status/reviews/HELPER_WIRE_RETIREMENT_20261118.md`.

`baseline.json` freezes revision/dirty state and original-file identities.
`originals/` preserves the seven original inputs. `source_inputs_before.json`
binds 667 relevant inputs including existing dirty tests; exactly three source
inputs changed in the focused source set. `dirty_input_manifest.json` and
`dirty_inputs/` preserve ten original dirty inputs in that set so a clean base
revision cannot silently substitute different test/config bytes.
`test_matrix.json` is the independent
before/after required file set. Exact collected IDs and per-case results are
bound in summary/JUnit, not inferred from a new test count.

Each recorded case has `<case>.json` (argv/cwd/start/elapsed/exit/limits) and
`<case>.log` (complete stdout/stderr). Cases beginning baseline_tests and
baseline_layout preserve initial plugin collection failures. private_build
preserves the initial missing CMake dependency-path failure; build_v2 uses a
new build directory with an explicit dependency prefix. These are offline
failures, consume no product workload/seed and start no nodes.

Generated CMake logs/caches containing original trailing whitespace are stored
losslessly as `.gz`. `compressed_artifacts.json` maps the recorded original
paths to their compressed paths and binds both SHA256s. Use `gzip -cd PATH.gz`
to inspect them; the JSON command receipts retain their original output paths.
The initial staged whitespace-check failure is preserved the same way. No
original log bytes were trimmed and no whitespace rule was disabled.

`private_paths.json` identifies a disposable complete prefix and build trees in
/tmp. Dependency files were copied, never hard-linked, from shared install;
`copied_prefix.json` binds them. luggage_planning was freshly built/installed
with CMake/ament there. `private_build_v2.log` contains every actual command;
`cmake_records/` preserves both configure identities. Runtime install checks use
the existing official checker through a cleared environment and local_setup.
`installed_behavior.py` copies two unchanged test files outside the source tree
and verifies every loaded planning origin belongs to the private install.
The /tmp trees are not durable evidence; identities, checks and logs here are.

`shared_install_before/after.json` exclude Python caches, retain file-set and
byte identity, and demonstrate the shared production install was not replaced.
`frame_baseline_result/` is a failed whole-inventory gate, not a pass receipt.
It preserves the existing F19 missing-source failure and 50 passing offline
cases. The additional pointer audit also records the existing F24 source gap;
historical proof bytes/states remain unchanged.

Task-local Python scripts here explain/replay the offline inspections and
packaging procedure; they are evidence, not new project deployment commands.
Use a fresh output/prefix before replay; run_case refuses an existing case name.
There is no sensor window or simulator teardown for these cases. Full-chain
runtime execution and new frame runtime certification remain not_evaluated.
