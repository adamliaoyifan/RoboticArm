# Exact model identity audit

Read-only audit on base `d720dc1d6915896bad18ce8e1bc092336c605456`; no
simulation, build, native service launch, geometry change, or scored run.

## Observation

The original `original3/runtime/robot.urdf` (23,260 bytes) and `robot.srdf`
(6,115 bytes), concatenated without a separator, hash to
`51df00b411c9bbf57390a2a256828d195b637becd2b3ab31a5f77a49005624a5`.
This exactly matches all five independent recorded identity fields/inputs:
the original launch manifest, historical prepare local-check request,
g3 P0 replay request, g3 P0 native response, and g3 replay YAML model strings.
The YAML strings also compare byte-for-byte equal to both archived files.

Consequently, g3 REPORT.md and missing_inputs.json's claim that the original
robot description was not byte-archived is contradicted by the archive.
P1 remains unexecuted; missing model identity cannot justify that outcome.
P0's identity alignment was a no-op for the preserved final request/response.
The injected-column P2/P3 scenes remain synthetic mechanism controls.

## Source-established mechanism

`sim_world.launch.py` passes the expanded model to `operation_composition`.
`operation_launch.py` wraps that exact string in a string-valued ROS
`ParameterValue`, writes it directly to `robot.urdf`, writes the semantic
string directly to `robot.srdf`, and records SHA256 of UTF-8 `(xml + semantic)`.
The native `grasp_local_check_node.cpp` reads those two string parameters and
hashes their concatenation; `snapshot_joint_path_node.cpp` uses the same
contract. The original evidence and native replay response agree with it.

The earlier g3 `t5_start_services.sh` shell command strips trailing newlines
then appends one. Since the original URDF has no trailing newline, this
changes its input bytes and combined hash to
`47adfca3fc13814feafa13d6f2fbd953e4085f92505ee697634d523d39b7fb3c`.
The later `t5_start_local.sh` uses YAML; its preserved parameters are exact.
The shell transformation is demonstrated, but this audit does not infer
which intermediate service process produced an unpreserved mismatch.

## Reproduction and limits

Run `scripts/production/run.sh python3 docs/status/evidence/retreat_feasibility/20261120/codex_identity_audit/audit.py`.
The script asserts byte equality and all six hashes, decodes the historical
and replay CDRs, and prints the preserved `result.json` summary. It performs
no ROS service calls. Historical reports are left intact and corrected here.
No production defect was demonstrated, so no production patch is warranted.
